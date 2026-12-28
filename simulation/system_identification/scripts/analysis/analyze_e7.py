"""E7, option B. Straight passes -> drag coefficients K_D_perp and K_D_par. Needs E1, E4.

Run: python analyze_e7.py --config CFB-A [--sim]
Method, in the body frame:  R^T (m dv/dt + m g e3) - e3 k_F sum(Omega^2)  =  K_D W R^T v + b,
        W = sum(Omega). The offset b (one per flight) takes errors that do not depend
        on the speed: a small tilt error of the estimate, or an error in k_F.
Cross-check for K_D_perp: the accelerometer feels the drag directly, m g acc_xy.
"""
import numpy as np
from scipy.signal import butter, filtfilt

import common as c

DT, CUTOFF_HZ = 0.01, 5.0


def load(a, base):
    """One flight on a common 10 ms time base, everything through the same filter."""
    m, k_F = a.need("m"), a.need("k_F")
    motors, imu, att, pv = (c.read_csv(f"{base}_{k}.csv") for k in ("motors", "imu", "att", "posvel"))
    keep = np.char.startswith(motors["label"], "fwd") | np.char.startswith(motors["label"], "back")
    t_m = motors["t_ms"] / 1000
    t = np.arange(t_m[keep][0], t_m[keep][-1], DT)
    b_f, a_f = butter(2, CUTOFF_HZ * 2 * DT)

    def on_grid(log, values):
        return c.resample(t, log["t_ms"] / 1000, values)
    omega = on_grid(motors, c.fill(t_m, c.speeds(motors)))
    v = on_grid(pv, np.column_stack([pv[f"v{k}_m_s"] for k in "xyz"]))
    acc = on_grid(imu, np.column_stack([imu[f"acc_{k}_g"] for k in "xyz"]))
    R = on_grid(att, c.rotations(att).reshape(-1, 9)).reshape(-1, 3, 3)
    dv = np.gradient(filtfilt(b_f, a_f, v, axis=0), DT, axis=0)
    force = np.einsum("nji,nj->ni", R, m * (dv + [0, 0, c.G]))
    force[:, 2] -= k_F * np.sum(omega**2, axis=1)
    wind = omega.sum(axis=1)[:, None] * np.einsum("nji,nj->ni", R, v)       # W R^T v
    return (filtfilt(b_f, a_f, x, axis=0) for x in (force, wind, m * c.G * acc))


def slope(points):
    """Common slope of all flights, with an own offset for every flight."""
    X = np.zeros((sum(len(x) for x, _ in points), 1 + len(points)))
    row = 0
    for k, (x, _) in enumerate(points):
        X[row:row + len(x), 0], X[row:row + len(x), 1 + k] = x, 1
        row += len(x)
    b, _, _ = c.least_squares(X, np.concatenate([y for _, y in points]))
    return b


def main(argv=None):
    a = c.start("E7", __doc__, argv)
    pose, felt = {"perp": [], "par": []}, []
    for info, base in a.runs():
        force, wind, acc = load(a, base)
        k = "xyz".index(info["axis"])
        pose["par" if k == 2 else "perp"].append((wind[:, k], force[:, k]))
        if k != 2:
            felt.append((wind[:, k], acc[:, k]))

    figure, axes = c.plt.subplots(1, 2, figsize=(9, 3.8))
    for ax, (kind, points) in zip(axes, pose.items()):
        if not points:
            c.check(False, f"no flight for K_D_{kind}")
            continue
        b = slope(points)
        # neighbouring samples are not independent, so the interval comes from
        # blocks of 2 s and not from the regression
        blocks = [slope([(x[i:i + 200], y[i:i + 200])])[0] for x, y in points
                  for i in range(0, len(x) - 199, 200) if np.std(x[i:i + 200]) > 0.3 * np.std(x)]
        a.save(f"K_D_{kind}", b[0], c.mean_ci(blocks)[1], "kg/rad", len(blocks))
        for (x, y), offset in zip(points, b[1:]):
            ax.plot(x, 1000 * (y - offset), ".", ms=1, alpha=0.3)
        x = np.array([min(x.min() for x, _ in points), max(x.max() for x, _ in points)])
        ax.plot(x, 1000 * b[0] * x, "k-", lw=1.2)
        ax.set(xlabel="sum(Omega) x speed [rad m/s^2]", ylabel="drag force [mN]", title=f"K_D_{kind}")
        c.check(b[0] < 0, "the drag is against the motion (negative sign)")
    a.plot(figure, "drag")
    if felt:
        direct, main_value = slope(felt)[0], a.params["K_D_perp"]["value"]
        c.check(abs(direct / main_value - 1) < 0.3,
                f"K_D_perp from the accelerometer {direct:.2e}, from the motion {main_value:.2e} (limit 30 %)")


if __name__ == "__main__":
    main()
