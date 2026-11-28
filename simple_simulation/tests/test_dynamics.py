"""Unit tests (test_dynamics). Run: python -m unittest discover -s simple_simulation/tests -t .  All values SI."""
import unittest
import numpy as np

from simple_simulation.params import crazyflie_brushless
from simple_simulation.dynamics import State, rk4_step


def run(s, f, M, veh, T, dt=1e-3):
    for _ in range(int(round(T / dt))):
        s = rk4_step(s, f, M, veh, dt)
    return s


class TestDynamics(unittest.TestCase):
    def setUp(self):
        self.v = crazyflie_brushless()
        self.s0 = State(np.zeros(3), np.zeros(3), np.eye(3), np.zeros(3))

    def test_free_fall_is_positive_z(self):
        s = run(self.s0, 0.0, np.zeros(3), self.v, 1.0)
        self.assertAlmostEqual(s.x[2], 0.5 * self.v.g, places=6)   # z-down: falling = +z
        self.assertAlmostEqual(s.v[2], self.v.g, places=6)

    def test_hover(self):
        s = run(self.s0, self.v.m * self.v.g, np.zeros(3), self.v, 2.0)
        self.assertLess(np.abs(s.x).max(), 1e-9)

    def test_torque_free_spin(self):
        s0 = self.s0.copy()
        s0.W = np.array([0.0, 0.0, 5.0])
        s = run(s0, 0.0, np.zeros(3), self.v, 10.0)
        self.assertAlmostEqual(np.linalg.norm(s.W), 5.0, places=6)
        np.testing.assert_allclose(s.R.T @ s.R, np.eye(3), atol=1e-12)

    def test_roll_torque(self):
        M = np.array([self.v.J[0, 0] * 1.0, 0, 0])   # 1 rad/s^2
        s = run(self.s0, 0.0, M, self.v, 0.1)
        self.assertAlmostEqual(s.W[0], 0.1, places=6)


if __name__ == "__main__":
    unittest.main()
