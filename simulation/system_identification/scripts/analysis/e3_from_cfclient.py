"""E3 from the cfclient recordings of 2026-12-29 (Inerita-*.csv). Added when the lab work was wrapped up.

Run: python e3_from_cfclient.py [--L-xy 430] [--L-z 330]

analyze_e3.py cannot read these files: they come from cfclient (columns Timestamp [ms], gyro.* [deg/s]), not from
e3_pendulum.py. For x and y this fits (E3.1) in 4 s windows, extrapolates the period to zero swing size (T against
angle^2) and uses (E3.2). For z it only prints the three mixed oscillations. It writes no files.
"""
import argparse

import numpy as np
from scipy.optimize import curve_fit, least_squares

import common as c

M, D = 40.88e-3, 69.4e-3        # kg, m, given by the team


def inertia(period, length):
    return M * c.G * D**2 * period**2 / (16 * np.pi**2 * length)


def windows(t, w, seconds=4.0):
    """Period [s], angle amplitude [deg] and rate amplitude [deg/s] of every good window."""
    def swing(t, a, b, sigma, period, offset):
        phase = 2 * np.pi * t / period
        return np.exp(-sigma * t) * (a * np.cos(phase) + b * np.sin(phase)) + offset
    out = []
    for start in np.arange(t[0], t[-1] - seconds, seconds / 2):
        k = (t >= start) & (t < start + seconds)
        x, y = t[k] - start - seconds / 2, w[k]
        try:
            p, _ = curve_fit(swing, x, y, p0=[np.ptp(y) / 4, np.ptp(y) / 4, 0, 1.01, y.mean()])
        except RuntimeError:
            continue
        rate = np.hypot(p[0], p[1])
        r2 = 1 - np.var(y - swing(x, *p)) / np.var(y)
        if r2 > 0.98 and rate > 3 and 0.8 < p[3] < 1.3:
            out.append((p[3], rate * p[3] / (2 * np.pi), rate))
    return np.array(out)


def three_periods(t, w):
    """The three damped oscillations in a z recording, starting after the largest peak."""
    k = t > t[np.argmax(np.abs(w))] + 1
    t, w = t[k] - t[k][0], w[k]

    def parts(q):
        X = np.column_stack([f(2 * np.pi * t / T) * np.exp(-s * t) for T, s in zip(q[:3], q[3:])
                             for f in (np.cos, np.sin)] + [np.ones_like(t)])
        b = np.linalg.lstsq(X, w, rcond=None)[0]
        return w - X @ b, b
    fit = least_squares(lambda q: parts(q)[0], [1.05, 1.14, 1.23, .02, .02, .02],
                        bounds=([.98, 1.09, 1.18, -.05, -.05, -.05], [1.09, 1.18, 1.32, .5, .5, .5]))
    rest, b = parts(fit.x)
    return fit.x[:3], np.hypot(b[0:6:2], b[1:6:2]), 1 - np.var(rest) / np.var(w)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--L-xy", type=float, default=430, help="free thread length for x and y [mm]")
    parser.add_argument("--L-z", type=float, default=330, help="thread length to the knot for z [mm]")
    args = parser.parse_args()
    for axis in "xy":
        results = []
        for path in sorted((c.ROOT / "data").glob(f"Inerita-{axis}{axis}-Measurement-*.csv")):
            d = c.read_csv(path)
            w = d[f"gyro.{axis}"]
            v = windows((d["Timestamp"] - d["Timestamp"][0]) / 1000, w)
            small = v[v[:, 1] < 20] if np.sum(v[:, 1] < 20) >= 4 else v
            slope, T0 = np.polyfit(small[:, 1] ** 2, small[:, 0], 1)
            results.append(inertia(T0, args.L_xy / 1000))
            print(f"{path.name}: T0 = {T0:.4f} s from {len(small)} windows with {small[:, 1].min():.1f} to "
                  f"{small[:, 1].max():.1f} deg, I = {results[-1]:.3e} kg m^2, peak {np.abs(w).max():.0f} deg/s")
        print(f"  I_{axis}{axis} = {np.mean(results):.3e} kg m^2 (mean of {len(results)}, L = {args.L_xy:g} mm)\n")
    for path in sorted((c.ROOT / "data").glob("Inerita-zz-Measurement-*.csv")):
        d = c.read_csv(path)
        T, size, r2 = three_periods((d["Timestamp"] - d["Timestamp"][0]) / 1000, d["gyro.z"])
        print(f"{path.name}: periods " + ", ".join(f"{p:.3f} s ({a:.0f} deg/s)" for p, a in zip(T, size))
              + f", R^2 = {r2:.3f}")
    low, middle, high = (inertia(T, args.L_z / 1000) for T in (1.10, 1.15, 1.19))
    print(f"  I_zz ESTIMATE for a twist period of 1.10 / 1.15 / 1.19 s: {low:.2e} / {middle:.2e} / {high:.2e} kg m^2 "
          f"(L = {args.L_z:g} mm).\n  The twist period itself comes from a sway model that was not saved as a script.")


if __name__ == "__main__":
    main()
