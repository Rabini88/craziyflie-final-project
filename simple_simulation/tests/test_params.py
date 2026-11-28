"""Unit tests (test_params). Run: python -m unittest discover -s simple_simulation/tests -t .  All values SI."""
import unittest
import numpy as np

from simple_simulation.params import crazyflie_brushless, lee_gains_scaled


class TestVehicle(unittest.TestCase):
    def setUp(self):
        self.v = crazyflie_brushless()

    def test_table_ii_values(self):
        self.assertEqual(self.v.m, 0.044)
        np.testing.assert_allclose(np.diag(self.v.J), [3.3e-5, 3.6e-5, 5.9e-5])
        self.assertEqual(self.v.ell, 0.0707)

    def test_no_guards_variant(self):
        v = crazyflie_brushless(guards=False)
        self.assertEqual(v.m, 0.040)
        np.testing.assert_allclose(np.diag(v.J), [1.8e-5, 2.4e-5, 3.0e-5])

    def test_thrust_curve(self):
        self.assertAlmostEqual(self.v.F_max, 0.289, places=9)
        self.assertAlmostEqual(4 * self.v.thrust(self.v.omega_hover), self.v.m * self.v.g, places=9)
        self.assertAlmostEqual(self.v.omega_hover, 1593.6, delta=1.0)
        self.assertAlmostEqual(self.v.kappa, 3.39e-3, delta=1e-5)


class TestGains(unittest.TestCase):
    def test_scaled_gains(self):
        g = lee_gains_scaled(crazyflie_brushless())
        self.assertAlmostEqual(g.kx, 16 * 0.044)
        self.assertAlmostEqual(g.kv, 5.6 * 0.044)
        self.assertAlmostEqual(g.kR, 3.651e-3, delta=3.651e-6)
        self.assertAlmostEqual(g.kW, 1.053e-3, delta=1.053e-6)


if __name__ == "__main__":
    unittest.main()
