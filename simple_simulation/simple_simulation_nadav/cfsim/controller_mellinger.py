"""
Mellinger (geometric) controller, the same idea as controller_mellinger.c.

ELI5:
  1. How far am I from where I should be?               -> position error
  2. Which force arrow do I need to fix it?               -> F_des
  3. Tilt the drone so its "roof" points along that arrow -> R_des
  4. How wrong is my tilt right now?                      -> e_R (on SO(3))
  5. Twist the drone to fix the tilt                      -> torques
  6. Mixer turns thrust + torques into 4 motor commands.

Inputs  : estimated state (pos, vel in world, quaternion, gyro) + reference
Outputs : total thrust T [N] and torques tau [N m] (body frame)
"""
import numpy as np
from .params import G
from .rotations import quat_to_rot, vee

E3 = np.array([0.0, 0.0, 1.0])


class MellingerController:
    def __init__(self, params, gains, dt):
        self.p = params
        self.k = gains
        self.dt = dt
        self.i_err = np.zeros(3)
        self.J = params.J
        # values kept for logging / plots
        self.last = {}

    def reset(self):
        self.i_err[:] = 0.0

    def compute(self, ref, pos, vel, q, omega):
        k = self.k
        R = quat_to_rot(q)

        # ---------- step 1: errors ----------
        e_p = ref.pos - pos
        e_v = ref.vel - vel
        self.i_err += e_p * self.dt
        self.i_err[0:2] = np.clip(self.i_err[0:2], -k.i_limit_xy, k.i_limit_xy)
        self.i_err[2] = np.clip(self.i_err[2], -k.i_limit_z, k.i_limit_z)

        # ---------- step 2: desired force vector (world) ----------
        Kp = np.array([k.kp_xy, k.kp_xy, k.kp_z])
        Kd = np.array([k.kd_xy, k.kd_xy, k.kd_z])
        Ki = np.array([k.ki_xy, k.ki_xy, k.ki_z])
        F_des = self.p.mass * (ref.acc + G * E3) + Kp * e_p + Kd * e_v + Ki * self.i_err

        # ---------- step 3: thrust and desired attitude ----------
        z_B = R @ E3
        thrust = max(F_des @ z_B, 0.0)            # only the part we can push right now

        norm_F = np.linalg.norm(F_des)
        z_B_des = F_des / norm_F if norm_F > 1e-6 else E3
        x_C = np.array([np.cos(ref.yaw), np.sin(ref.yaw), 0.0])
        y_B_des = np.cross(z_B_des, x_C)
        y_B_des /= np.linalg.norm(y_B_des)
        x_B_des = np.cross(y_B_des, z_B_des)
        R_des = np.column_stack([x_B_des, y_B_des, z_B_des])

        # ---------- step 4: attitude error on SO(3) ----------
        e_R = 0.5 * vee(R_des.T @ R - R.T @ R_des)
        omega_des = np.array([0.0, 0.0, ref.yaw_rate])  # simple: ignore roll/pitch rate feedforward
        e_w = omega - omega_des

        # ---------- step 5: torques ----------
        KR = np.array([k.kR_xy, k.kR_xy, k.kR_z])
        Kw = np.array([k.kw_xy, k.kw_xy, k.kw_z])
        tau = -KR * e_R - Kw * e_w
        if k.gyroscopic_feedforward:
            tau += np.cross(omega, self.J @ omega)

        self.last = dict(F_des=F_des, R_des=R_des, e_R=e_R, e_w=e_w, thrust=thrust, tau=tau)
        return thrust, tau
