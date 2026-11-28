"""Unit tests (test_sim). Run: python -m unittest discover -s simple_simulation/tests -t .  All values SI."""
import unittest
from dataclasses import replace

import numpy as np

from simple_simulation import frames
from simple_simulation.params import Vehicle, Gains
from simple_simulation.sim import simulate
from simple_simulation.trajectories import SCENARIOS


def final_err(log):
    return np.linalg.norm(log["ex"][-1])


class TestScenarios(unittest.TestCase):
    def test_hover(self):
        log = simulate(SCENARIOS["hover"])
        self.assertLess(np.abs(log["ex"]).max(), 1e-6)

    def test_step_ideal_and_graefe(self):
        for mode in ("ideal", "graefe"):
            with self.subTest(mode=mode):
                self.assertLess(final_err(simulate(SCENARIOS["step"], motor_mode=mode)), 0.01)

    def test_figure8_graefe(self):
        log = simulate(SCENARIOS["figure8"], motor_mode="graefe")
        last = log["t"] > log["t"][-1] - 4
        rms = np.sqrt(np.mean(np.sum(log["ex"][last] ** 2, axis=1)))
        self.assertLess(rms, 0.05)

    def test_flip_recovery(self):
        for mode in ("ideal", "graefe"):
            with self.subTest(mode=mode):
                log = simulate(SCENARIOS["flip"], motor_mode=mode)
                self.assertGreater(log["psi"][0], 1.99)
                t_below_1 = log["t"][np.argmax(log["psi"] < 1)]
                self.assertLess(t_below_1, 2.0)
                self.assertLess(final_err(log), 0.05)

    def test_gain_scaling_preserves_dynamics(self):
        # D5: Lee's 4.34 kg vehicle with Lee's gains vs Crazyflie with scaled gains -> same flip timing
        k = 200  # thrust curve scaled only so a hover point exists (ideal mode uses it for kappa only)
        lee = Vehicle(m=4.34, J=np.diag([0.0820, 0.0845, 0.1377]), ell=0.4455, T_motor=0.05,
                      K_motor=2900, Jm=0.0,
                      thrust_poly=tuple(k * c for c in (-0.23, 0.562, -0.043, 0.0)),
                      torque_poly=tuple(k * c for c in (-3.4e-4, 8.7e-4, 2.9e-4, 0.0)))
        sc = replace(SCENARIOS["flip"], duration=2.0)
        L1 = simulate(sc, veh=lee, gains=Gains(16 * 4.34, 5.6 * 4.34, 8.81, 2.54))
        L2 = simulate(sc)
        t1 = L1["t"][np.argmax(L1["psi"] < 1)]
        t2 = L2["t"][np.argmax(L2["psi"] < 1)]
        self.assertAlmostEqual(t1, t2, delta=0.05 * t1)

    def test_lee_helix(self):
        self.assertLess(final_err(simulate(SCENARIOS["lee_helix"])), 0.05)

    def test_zup_altitude_positive(self):
        log = simulate(SCENARIOS["step"])
        x_up, _, _, _ = frames.state_to_zup(log["x"][-1], log["v"][-1], log["R"][-1], log["W"][-1])
        self.assertAlmostEqual(x_up[2], 1.5, delta=0.01)

    def test_nan_raises(self):
        sc = SCENARIOS["hover"]
        s0 = sc.s0.copy()
        s0.x = np.array([np.nan, 0, 0])
        with self.assertRaises(FloatingPointError):
            simulate(replace(sc, s0=s0))


if __name__ == "__main__":
    unittest.main()
