"""Unit tests (test_motors). Run: python -m unittest discover -s simple_simulation/tests -t .  All values SI."""
import unittest
import numpy as np

from simple_simulation.params import crazyflie_brushless
from simple_simulation.motors import MotorModel, allocate_moment_priority, mixer_matrix


class TestMotors(unittest.TestCase):
    def setUp(self):
        self.v = crazyflie_brushless()

    def test_bad_mode(self):
        with self.assertRaises(ValueError):
            MotorModel(self.v, mode="magic")

    def test_hover_ideal(self):
        mm = MotorModel(self.v, "ideal")
        mm.set_command(self.v.m * self.v.g, np.zeros(3))
        f, M, F = mm.step(1e-3)
        self.assertAlmostEqual(f, self.v.m * self.v.g, places=6)
        np.testing.assert_allclose(M, 0, atol=1e-9)

    def test_roll_reproduced(self):
        mm = MotorModel(self.v, "ideal")
        Mcmd = np.array([1e-4, 0, 0])
        mm.set_command(self.v.m * self.v.g, Mcmd)
        f, M, F = mm.step(1e-3)
        np.testing.assert_allclose(M, Mcmd, rtol=0.02, atol=2e-6)

    def test_pitch_up_raises_front_rotors(self):
        # FRD: positive M_y = nose up -> front rotors (1, 4) push harder than rear (2, 3)
        mm = MotorModel(self.v, "ideal")
        mm.set_command(self.v.m * self.v.g, np.array([0, 1e-4, 0]))
        _, _, F = mm.step(1e-3)
        self.assertGreater(F[0] + F[3], F[1] + F[2])

    def test_graefe_time_constant(self):
        mm = MotorModel(self.v, "graefe")
        Om0 = mm.Omega.copy()
        mm.set_command(1.2 * self.v.m * self.v.g, np.zeros(3))
        target = mm.u * self.v.K_motor
        for _ in range(50):          # 50 x 1 ms = T
            mm.step(1e-3)
        frac = (mm.Omega - Om0) / (target - Om0)
        np.testing.assert_allclose(frac, 1 - np.exp(-1), atol=0.02)

    def test_ideal_allows_negative_thrust(self):
        # Lee2010's model: upside-down command f < 0 is applied as is (Lee Fig. 5(e))
        mm = MotorModel(self.v, "ideal")
        mm.set_command(-0.4, np.array([-1e-4, 0, 0]))
        f, M, _ = mm.step(1e-3)
        self.assertAlmostEqual(f, -0.4)
        np.testing.assert_allclose(M, [-1e-4, 0, 0], atol=1e-12)

    def test_allocation_saturation(self):
        A_inv = np.linalg.inv(mixer_matrix(self.v))
        Fm = self.v.F_max
        F = allocate_moment_priority(A_inv, 10.0, np.zeros(3), Fm)
        np.testing.assert_allclose(F, Fm)
        F = allocate_moment_priority(A_inv, 0.0, np.array([1.0, -1.0, 1.0]), Fm)
        self.assertTrue(np.all(F >= -1e-12) and np.all(F <= Fm + 1e-12))

    def test_allocation_keeps_moment_when_thrust_negative(self):
        # Upside down: f < 0 requested.  Moment must survive (plain clipping loses it -> no flip).
        A = mixer_matrix(self.v)
        M_flu = np.array([1e-4, 0, 0])
        F = allocate_moment_priority(np.linalg.inv(A), -0.4, M_flu, self.v.F_max)
        np.testing.assert_allclose((A @ F)[1:], M_flu, atol=1e-12)
        self.assertTrue(np.all(F >= -1e-12))


if __name__ == "__main__":
    unittest.main()
