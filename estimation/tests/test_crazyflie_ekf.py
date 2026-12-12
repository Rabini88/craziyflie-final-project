"""Tests for estimation.crazyflie_ekf. Run from the repo root:

    python -m unittest discover -s estimation/tests -t .

Needs the firmware bindings built once (bash estimation/crazyflie_ekf/firmware/build_cffirmware.sh).
"""
import unittest

import numpy as np

from estimation.crazyflie_ekf import CrazyflieEKF, FirmwareEKF, SimEstimator, ImuNoise, MocapNoise
from estimation.crazyflie_ekf.rotations import expm_so3, rot_to_quat_xyzw, quat_xyzw_to_rot

G = 9.81


def rot_err_deg(Ra, Rb):
    c = np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1)
    return np.degrees(np.arccos(c))


class TestSIWrapper(unittest.TestCase):
    def test_same_numbers_as_firmware_units(self):
        """The SI wrapper only converts units: it must give the firmware's exact numbers."""
        rng = np.random.default_rng(3)
        a, b = CrazyflieEKF(), FirmwareEKF()
        for k in range(300):
            acc = np.array([0, 0, G]) + rng.normal(0, 0.2, 3)
            gyro = rng.normal(0, 0.05, 3)
            a.add_imu(acc, gyro)
            b.add_imu(acc / G, np.degrees(gyro))
            if k % 10 == 0:
                pos, q = rng.normal(0, 0.01, 3), np.array([0, 0, 0, 1.0])
                a.add_mocap(pos, q)
                b.add_ext_pose(pos, q)
            out = a.step(False)
            b.step(False)
        np.testing.assert_allclose(out.x, b.position, atol=1e-9)
        np.testing.assert_allclose(out.v, b.velocity_world, atol=1e-9)
        np.testing.assert_allclose(out.q, b.quat_xyzw, atol=1e-9)
        np.testing.assert_allclose(out.Omega, gyro)

    def test_valid_flag_waits_for_mocap(self):
        ekf = CrazyflieEKF()
        ekf.add_imu([0, 0, G], [0, 0, 0])
        self.assertFalse(ekf.step(False).valid)
        ekf.add_imu([0, 0, G], [0, 0, 0])
        ekf.add_mocap([0, 0, 0], [0, 0, 0, 1])
        self.assertTrue(ekf.step(False).valid)

    def test_extpose_needs_quaternion(self):
        with self.assertRaises(ValueError):
            CrazyflieEKF().add_mocap([0, 0, 0])


class TestSimEstimator(unittest.TestCase):
    def _sit(self, frame, x_true, R_true, seconds=2.0, step=0.002, **kw):
        est = SimEstimator(frame=frame, **kw)
        n = int(seconds / step)
        for i in range(n + 1):
            out = est.update(i * step, x_true, np.zeros(3), R_true, np.zeros(3), is_flying=False)
        return out

    def test_parked_zup(self):
        """Sitting still: position converges to mocap, attitude to truth, velocity ~0."""
        R = expm_so3([0, 0, 0.7])                       # 40 deg yaw, EKF starts at yaw 0
        out = self._sit("zup", np.array([0.5, -0.3, 0.0]), R)
        self.assertTrue(out.valid)
        self.assertLess(np.linalg.norm(out.x - [0.5, -0.3, 0.0]), 0.005)
        self.assertLess(np.linalg.norm(out.v), 0.02)
        self.assertLess(rot_err_deg(out.R, R), 1.0)
        np.testing.assert_allclose(quat_xyzw_to_rot(out.q), out.R, atol=1e-6)

    def test_parked_zdown(self):
        """Same in the Lee/z-down convention: outputs come back in z-down."""
        P = np.diag([1.0, -1.0, -1.0])
        R_up = expm_so3([0, 0, 0.7])
        R_down = P @ R_up @ P
        x_down = np.array([0.5, 0.3, 0.0])
        out = self._sit("zdown", x_down, R_down)
        self.assertLess(np.linalg.norm(out.x - x_down), 0.005)
        self.assertLess(rot_err_deg(out.R, R_down), 1.0)

    def test_extpos_cannot_see_yaw_at_rest(self):
        """extPos measures no attitude, so a yaw error stays while parked (known firmware behaviour)."""
        R = expm_so3([0, 0, 0.5])
        out = self._sit("zup", np.zeros(3), R, mocap_mode="extpos")
        self.assertGreater(rot_err_deg(out.R, R), 20.0)


class TestClosedLoop(unittest.TestCase):
    def test_hover_on_the_estimate(self):
        """A simple z-up sim (RK4 rigid body + PD/Lee-style hover) flies on the EKF estimate."""
        m, J = 0.039, np.diag([2.0e-5, 2.0e-5, 3.8e-5])
        dt = 0.002
        x, v, R, W = np.array([0.0, 0.0, 0.0]), np.zeros(3), np.eye(3), np.zeros(3)
        xd = np.array([0.2, -0.1, 1.0])
        est = SimEstimator(frame="zup", seed=4)
        errs = []
        for i in range(int(6.0 / dt)):
            t = i * dt
            flying = t >= 0.5
            e = est.update(t, x, v, R, W, is_flying=flying)
            if not flying:
                f, M = 0.0, np.zeros(3)
            else:
                # Lee 2010 controller in z-up form, on the ESTIMATE
                kx, kv, kR, kW = 0.8, 0.3, 9.7e-3, 7.5e-4
                ref = xd if t > 1.5 else np.array([0, 0, 0]) + (t - 0.5) * xd
                Fd = -kx * (e.x - ref) - kv * e.v + m * G * np.array([0, 0, 1.0])
                f = Fd @ e.R[:, 2]
                b3 = Fd / np.linalg.norm(Fd)
                b2 = np.cross(b3, [1.0, 0, 0]); b2 /= np.linalg.norm(b2)
                Rd = np.column_stack((np.cross(b2, b3), b2, b3))
                S = Rd.T @ e.R - e.R.T @ Rd
                eR = 0.5 * np.array([S[2, 1], S[0, 2], S[1, 0]])
                M = -kR * eR - kW * e.Omega + np.cross(e.Omega, J @ e.Omega)
            # truth: rigid body, z-up, floor at z = 0
            acc = np.array([0, 0, -G]) + f / m * R[:, 2]
            if x[2] <= 0 and acc[2] < 0:
                acc = np.zeros(3); v = np.zeros(3)
            v = v + dt * acc
            x = x + dt * v
            x[2] = max(x[2], 0.0)
            W = W + dt * np.linalg.solve(J, M - np.cross(W, J @ W))
            R = R @ expm_so3(W * dt)
            if t > 3.0:
                errs.append(np.linalg.norm(e.x - x))
        self.assertLess(np.linalg.norm(x - xd), 0.05)            # it flew to the setpoint
        self.assertLess(np.sqrt(np.mean(np.square(errs))), 0.01)  # estimate within 1 cm RMS
        self.assertEqual(est.ekf.n_resets, 0)


if __name__ == "__main__":
    unittest.main()
