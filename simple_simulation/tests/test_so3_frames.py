"""Unit tests (test_so3_frames). Run: python -m unittest discover -s simple_simulation/tests -t .  All values SI."""
import unittest
import numpy as np

from simple_simulation import so3, frames

LEE_CASE2_R0 = np.array([[1, 0, 0],
                         [0, -0.9995, -0.0314],
                         [0, 0.0314, -0.9995]])


class TestSO3(unittest.TestCase):
    def test_hat_is_cross_product(self):
        a, b = np.array([1.0, -2.0, 3.0]), np.array([0.5, 4.0, -1.0])
        np.testing.assert_allclose(so3.hat(a) @ b, np.cross(a, b))

    def test_vee_inverts_hat(self):
        w = np.array([0.3, -0.7, 1.1])
        np.testing.assert_allclose(so3.vee(so3.hat(w)), w)

    def test_orthonormalize(self):
        rng = np.random.default_rng(0)
        R = so3.orthonormalize(so3.rot_x(0.4) + 1e-3 * rng.standard_normal((3, 3)))
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(R), 1.0, places=12)

    def test_psi(self):
        self.assertAlmostEqual(so3.psi(np.eye(3), np.eye(3)), 0.0)
        self.assertAlmostEqual(so3.psi(so3.rot_x(np.pi), np.eye(3)), 2.0)
        # Lee2010 Sec. IV case II: "initial attitude error is 178 deg", Psi = 1 - cos(angle).
        # (The paper's text says "Psi(0) = 1.995"; the matrix it gives actually yields 1.9995.)
        angle = np.arctan2(0.0314, -0.9995)
        self.assertAlmostEqual(so3.psi(LEE_CASE2_R0, np.eye(3)), 1 - np.cos(angle), places=4)  # R0 printed to 4 d.p.
        self.assertGreater(angle, 178.0 * np.pi / 180.0)   # radians in code


class TestFrames(unittest.TestCase):
    def test_round_trip(self):
        x, v = np.array([1.0, 2, 3]), np.array([-1.0, 0.5, 2])
        R, W = so3.rot_x(0.3), np.array([0.1, 0.2, 0.3])
        out = frames.state_from_zup(*frames.state_to_zup(x, v, R, W))
        for a, b in zip(out, (x, v, R, W)):
            np.testing.assert_allclose(a, b)

    def test_identity_attitude_maps_to_identity(self):
        _, _, R, _ = frames.state_to_zup(np.zeros(3), np.zeros(3), np.eye(3), np.zeros(3))
        np.testing.assert_allclose(R, np.eye(3))

    def test_altitude_sign(self):
        # 1 m above ground in z-down is z = -1; in z-up it is +1
        self.assertAlmostEqual(frames.vec_to_zup(np.array([0, 0, -1.0]))[2], 1.0)


if __name__ == "__main__":
    unittest.main()
