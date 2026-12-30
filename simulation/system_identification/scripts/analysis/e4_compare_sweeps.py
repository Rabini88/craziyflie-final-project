"""E4: how much does the drifted third sweep change k_F and the motor speed lines? Writes no files.

Run: python e4_compare_sweeps.py
Compares the two good sweeps with all three, as measured and corrected for the scale's zero. The correction assumes
that the zero moved evenly from 0 at the start to 0.36 g just before level 7 and 0.41 g at the end (2026-12-30).
"""
import numpy as np

import common as c

RUNS = ["E4_CFB-A_20261230-203101-90_up", "E4_CFB-A_20261230-205202-91_down", "E4_CFB-A_20261230-211735-31_up"]


def load(run):
    d = c.read_csv(c.ROOT / "data" / f"{run}_levels.csv")
    omega = c.speeds(d)
    return {"grams": d["R_g"] - d["R0_g"], "S": np.sum(omega**2, axis=1), "omega": omega,
            "V_m": d["pwm_cmd"] / 65535 * d["vbat_mV"] / 1000}


def zero_shift(run):
    """Scale zero [g] at every level of the drifted sweep, from the times in the motor log."""
    d = c.read_csv(c.ROOT / "data" / f"{run}_motors.csv")
    on = d["t_ms"][d["pwm1"] > 0]
    t = np.array([d["t_ms"][d["label"] == f"L{n}"].mean() for n in range(1, 10)])
    return np.interp(t, [on[0], t[6] - 6000, on[-1]], [0, 0.36, 0.41])


def k_F(sweeps):
    S, F = (np.concatenate([s[k] for s in sweeps]) for k in ("S", "grams"))
    F = F * c.G / 1000
    each = [s["S"] @ s["grams"] * c.G / 1000 / (s["S"] @ s["S"]) for s in sweeps]
    k = S @ F / (S @ S)
    return k, c.mean_ci(each)[1], 1 - np.sum((F - k * S) ** 2) / np.sum((F - F.mean()) ** 2)


def main():
    sweeps = [load(r) for r in RUNS]
    corrected = dict(sweeps[2], grams=sweeps[2]["grams"] - zero_shift(RUNS[2]))
    cases = {"two good sweeps": sweeps[:2], "all three, as measured": sweeps,
             "all three, zero corrected": sweeps[:2] + [corrected]}
    base = k_F(sweeps[:2])[0]
    for name, case in cases.items():
        k, ci, r2 = k_F(case)
        print(f"{name:27s} k_F = {k:.4e} +- {ci:.1e} N s^2/rad^2 ({100 * (k / base - 1):+.2f} %), R^2 = {r2:.4f}")
    for name, case in list(cases.items())[:2]:
        print(f"\nOmega_i = c_0 + c_1 * PWM / 65535 * V_bat, {name}")
        for i in range(4):
            v, w = np.concatenate([s["V_m"] for s in case]), np.concatenate([s["omega"][:, i] for s in case])
            c_1, c_0 = np.polyfit(v, w, 1)
            print(f"  M{i + 1}: c_0 = {c_0:5.1f} rad/s, c_1 = {c_1:5.1f} rad/(s V)")


if __name__ == "__main__":
    main()
