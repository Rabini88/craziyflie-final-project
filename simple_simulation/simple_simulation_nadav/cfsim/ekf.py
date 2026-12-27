"""
Error-state EKF in the style of the Crazyflie (kalman_core.c, Mueller et al. 2015).

Filter state (9 numbers):
    p     position, world frame         [m]       x[0:3]
    v     velocity, BODY frame          [m/s]     x[3:6]
    delta small attitude error, body    [rad]     x[6:9]
plus a reference quaternion q (kept outside the vector).

ELI5: the filter keeps a guess (x, q) and a "cloud of doubt" (P).
  predict(): use the IMU to move the guess forward. The cloud grows.
  update_*(): a sensor says something. Compare it with what we expected,
              move the guess a bit toward it. The cloud shrinks.
"""
import numpy as np
from .params import G
from .rotations import skew, quat_to_rot, quat_mul, quat_conj, rotvec_to_quat, quat_normalize

E3 = np.array([0.0, 0.0, 1.0])
SP = slice(0, 3)   # position block
SV = slice(3, 6)   # velocity block
SD = slice(6, 9)   # attitude-error block


class CrazyflieEKF:
    def __init__(self, ekf_params, p0=(0.0, 0.0, 0.0), q0=(1.0, 0.0, 0.0, 0.0)):
        self.c = ekf_params
        self.x = np.zeros(9)
        self.x[SP] = p0
        self.q = np.array(q0, dtype=float)
        c = self.c
        self.P = np.diag([c.init_std_pos_xy, c.init_std_pos_xy, c.init_std_pos_z,
                          c.init_std_vel, c.init_std_vel, c.init_std_vel,
                          c.init_std_att_rp, c.init_std_att_rp, c.init_std_att_yaw]) ** 2
        self.n_updates = 0

    # ------------------------------------------------------------------ outputs
    @property
    def position(self):
        return self.x[SP].copy()

    @property
    def velocity_world(self):
        return quat_to_rot(self.q) @ self.x[SV]

    @property
    def quaternion(self):
        return self.q.copy()

    def std(self):
        return np.sqrt(np.diag(self.P))

    # ------------------------------------------------------------------ predict
    def predict(self, acc, gyro, dt):
        """acc, gyro: averaged IMU readings over dt (body frame)."""
        R = quat_to_rot(self.q)
        v = self.x[SV]
        g_body = R.T @ (G * E3)

        # Jacobian F of the continuous error dynamics (see report, section 6.2)
        F = np.zeros((9, 9))
        F[SP, SV] = R
        F[SP, SD] = -R @ skew(v)
        F[SV, SV] = -skew(gyro)
        F[SV, SD] = -skew(g_body)
        F[SD, SD] = -skew(gyro)
        A = np.eye(9) + F * dt

        # nominal (nonlinear) propagation
        v_dot = acc - np.cross(gyro, v) - g_body
        self.x[SP] += R @ v * dt + 0.5 * R @ v_dot * dt**2
        self.x[SV] += v_dot * dt
        self.q = quat_normalize(quat_mul(self.q, rotvec_to_quat(gyro * dt)))

        # covariance propagation + process noise (same shape as the firmware)
        c = self.c
        Q = np.zeros(9)
        Q[0:2] = (c.proc_noise_acc_xy * dt**2 + c.proc_noise_vel * dt + c.proc_noise_pos) ** 2
        Q[2] = (c.proc_noise_acc_z * dt**2 + c.proc_noise_vel * dt + c.proc_noise_pos) ** 2
        Q[3:5] = (c.proc_noise_acc_xy * dt + c.proc_noise_vel) ** 2
        Q[5] = (c.proc_noise_acc_z * dt + c.proc_noise_vel) ** 2
        Q[6:8] = (c.meas_noise_gyro_rp * dt + c.proc_noise_att) ** 2
        Q[8] = (c.meas_noise_gyro_yaw * dt + c.proc_noise_att) ** 2
        self.P = A @ self.P @ A.T + np.diag(Q)
        self._symmetrize()

    # ------------------------------------------------------------------ updates
    def _update(self, innovation, H, Rm):
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ innovation
        I_KH = np.eye(9) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ Rm @ K.T   # Joseph form: stays positive
        self._symmetrize()
        self._reset_attitude_error()
        self.n_updates += 1

    def update_position(self, pos_meas, std=None):
        """extPos: mocap gives position only."""
        std = self.c.ext_pos_std if std is None else std
        H = np.zeros((3, 9))
        H[:, SP] = np.eye(3)
        self._update(pos_meas - self.x[SP], H, np.eye(3) * std**2)

    def update_pose(self, pos_meas, q_meas, pos_std=None, quat_std=None):
        """extPose: mocap gives position AND attitude."""
        pos_std = self.c.ext_pos_std if pos_std is None else pos_std
        quat_std = self.c.ext_quat_std if quat_std is None else quat_std
        dq = quat_mul(quat_conj(self.q), q_meas)
        if dq[0] < 0:
            dq = -dq
        att_err = 2.0 * dq[1:4]                    # small-angle rotation vector
        H = np.zeros((6, 9))
        H[0:3, SP] = np.eye(3)
        H[3:6, SD] = np.eye(3)
        innov = np.concatenate([pos_meas - self.x[SP], att_err - self.x[SD]])
        Rm = np.diag([pos_std**2] * 3 + [quat_std**2] * 3)
        self._update(innov, H, Rm)

    def update_tof(self, distance, std=None):
        """Height sensor: measures z / cos(tilt)."""
        std = self.c.tof_std if std is None else std
        R = quat_to_rot(self.q)
        if R[2, 2] < 0.1:
            return
        predicted = self.x[2] / R[2, 2]
        H = np.zeros((1, 9))
        H[0, 2] = 1.0 / R[2, 2]
        self._update(np.array([distance - predicted]), H, np.array([[std**2]]))

    # ------------------------------------------------------------------ helpers
    def _reset_attitude_error(self):
        """Move delta into the quaternion and set delta back to zero."""
        d = self.x[SD].copy()
        if np.allclose(d, 0.0):
            return
        self.q = quat_normalize(quat_mul(self.q, rotvec_to_quat(d)))
        G_reset = np.eye(9)
        G_reset[SD, SD] = np.eye(3) - skew(0.5 * d)
        self.P = G_reset @ self.P @ G_reset.T
        self.x[SD] = 0.0

    def _symmetrize(self):
        self.P = 0.5 * (self.P + self.P.T)
