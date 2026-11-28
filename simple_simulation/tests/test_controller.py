"""Unit tests (test_controller). Run: python -m unittest discover -s simple_simulation/tests -t .  All values SI."""
import unittest
import numpy as np

from simple_simulation import so3
from simple_simulation.params import crazyflie_brushless, lee_gains_scaled
from simple_simulation.dynamics import State
from simple_simulation.controller import LeeController, Reference, desired_rates_fd

E1, E3 = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
LEE_CASE2_R0 = np.array([[1, 0, 0], [0, -0.9995, -0.0314], [0, 0.0314, -0.9995]])


class TestLeeController(unittest.TestCase):
    def setUp(self):
        self.v = crazyflie_brushless()
        self.c = LeeController(self.v, lee_gains_scaled(self.v), dt_c=2e-3)
        self.ref = Reference(np.array([0, 0, -1.0]), np.zeros(3), np.zeros(3), E1)

    def state(self, x=(0, 0, -1.0), R=np.eye(3)):
        return State(np.array(x, float), np.zeros(3), R.copy(), np.zeros(3))

    def test_hover(self):
        f, M, info = self.c.update(self.state(), self.ref)
        self.assertAlmostEqual(f, self.v.m * self.v.g, places=9)
        np.testing.assert_allclose(M, 0, atol=1e-12)
        np.testing.assert_allclose(info["Rd"], np.eye(3), atol=1e-12)
        self.assertAlmostEqual(info["psi"], 0.0)

    def test_too_low_pushes_harder(self):
        f, _, _ = self.c.update(self.state(x=(0, 0, -0.9)), self.ref)   # z-down: -0.9 is lower
        self.assertGreater(f, self.v.m * self.v.g)

    def test_too_far_forward_tilts_back(self):
        _, _, info = self.c.update(self.state(x=(0.1, 0, -1.0)), self.ref)
        # b3d = Rd e3 gets +x component -> thrust (-b3) points to -x, back toward target
        self.assertGreater(info["Rd"][0, 2], 0)

    def test_upside_down_finite(self):
        f, M, info = self.c.update(self.state(R=LEE_CASE2_R0), self.ref)
        self.assertGreater(info["psi"], 1.99)
        self.assertTrue(np.all(np.isfinite(M)))

    def test_guard_zero_force_vector(self):
        # Lee (13) violated: commanded acceleration = gravity -> A = 0
        ref = Reference(np.array([0, 0, -1.0]), np.zeros(3), self.v.g * E3, E1)
        f, M, info = self.c.update(self.state(), ref)
        self.assertTrue(np.isfinite(f) and np.all(np.isfinite(M)) and np.all(np.isfinite(info["Rd"])))

    def test_guard_b1d_parallel_b3d(self):
        ref = Reference(np.array([0, 0, -1.0]), np.zeros(3), np.zeros(3), E3)
        f, M, info = self.c.update(self.state(), ref)
        self.assertTrue(np.all(np.isfinite(info["Rd"])))
        np.testing.assert_allclose(info["Rd"].T @ info["Rd"], np.eye(3), atol=1e-9)


class TestDesiredRates(unittest.TestCase):
    def test_first_tick_zero(self):
        W, dW = desired_rates_fd(np.eye(3), None, None, 2e-3)
        np.testing.assert_allclose(W, 0)
        np.testing.assert_allclose(dW, 0)

    def test_finite_difference(self):
        W, dW = desired_rates_fd(so3.rot_x(0.002), np.eye(3), np.zeros(3), 2e-3)
        np.testing.assert_allclose(W, [1, 0, 0], atol=1e-6)
        np.testing.assert_allclose(dW, [500, 0, 0], atol=1e-3)


if __name__ == "__main__":
    unittest.main()
