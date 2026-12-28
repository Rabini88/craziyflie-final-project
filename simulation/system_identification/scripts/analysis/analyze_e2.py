"""E2. Caliper readings -> arm length L_a, lever arm ell and propeller radius R_p.

Run: python analyze_e2.py --config CFB-A [--sim]
"""
import numpy as np

import common as c


def main(argv=None):
    a = c.start("E2", __doc__, argv)
    info, _ = a.runs()[-1]
    # outer edges minus one shaft diameter = distance between the shaft centers
    d = {k: np.array(v) - info["shaft_mm"] for k, v in info["outer_mm"].items()}
    arm = (d["d13"] + d["d24"]) / 4
    lever = (d["sx_left"] + d["sx_right"] + d["sy_front"] + d["sy_rear"]) / 8
    radius = np.mean(list(info["prop_diameter_mm"].values()), axis=0) / 2
    for name, values in (("L_a", arm), ("ell", lever), ("R_p", radius)):
        value, ci = c.mean_ci(values)
        a.save(name, value / 1000, ci / 1000, "m", len(values))
    for name, keys in (("s_x", ("sx_left", "sx_right")), ("s_y", ("sy_front", "sy_rear"))):
        value, ci = c.mean_ci(np.mean([d[k] for k in keys], axis=0))
        a.save(name, value / 1000, ci / 1000, "m", 3)
    ratio = lever.mean() / (arm.mean() / np.sqrt(2))
    c.check(abs(ratio - 1) < 0.01, f"ell / (L_a / sqrt 2) = {ratio:.4f} (expected 1 within 1 %)")
    c.check(abs(arm.mean() - 50) < 1.5, f"L_a = {arm.mean():.2f} mm (nominal 50 mm)")


if __name__ == "__main__":
    main()
