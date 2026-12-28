"""E1. Scale readings -> mass m and center of mass x_CoG, y_CoG.

Run: python analyze_e1.py --config CFB-A [--sim]
"""
import numpy as np

import common as c


def main(argv=None):
    a = c.start("E1", __doc__, argv)
    info, _ = a.runs()[-1]                      # the newest session
    m, m_ci = c.mean_ci(info["masses_g"])
    a.save("m", m / 1000, m_ci / 1000, "kg", len(info["masses_g"]))
    c.check(m_ci < 0.1, f"mass known to {m_ci:.3f} g (goal 0.1 g)")
    parts = sum(info["parts_g"].values())
    c.check(abs(parts - m) < 0.2, f"sum of the parts {parts:.2f} g, total {m:.2f} g")
    c.check(33 < m < 50, "mass in the expected range, 34 to 44 g plus decks")
    for name, readings, distance in (("x_CoG", info["R_f_g"], info["a_x_mm"]),
                                     ("y_CoG", info["R_l_g"], info["a_y_mm"])):
        offsets = distance * (np.array(readings) / m - 0.5)
        value, ci = c.mean_ci(offsets)
        ci = np.hypot(ci, distance * 0.01 / m)      # at least the 0.01 g resolution of the scale
        a.save(name, value / 1000, ci / 1000, "m", len(readings))
        c.check(abs(value) < 2, f"{name} = {value:+.2f} mm (expected below 2 mm)")


if __name__ == "__main__":
    main()
