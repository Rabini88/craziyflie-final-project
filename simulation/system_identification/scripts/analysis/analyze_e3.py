"""E3. Pendulum gyro recordings -> I_xx, I_yy, I_zz and z_CoG. Needs E1 and E2.

Run: python analyze_e3.py --config CFB-A [--sim]
Method: FFT for a first guess, then a fit of the decaying cosine (E3.1), then
        I = m g d^2 T^2 / (16 pi^2 L)   (E3.2)
"""
import numpy as np
from scipy.optimize import curve_fit

import common as c

AXES = {"A": ("I_xx", "x"), "B": ("I_yy", "y"), "C": ("I_zz", "z")}


def swing(t, A, sigma, T, phase, offset):
    return A * np.exp(-sigma * t) * np.cos(2 * np.pi * t / T + phase) + offset


def fit_period(t, w):
    """Return the fit (A, sigma, T, phase, b), its error in T, and the size of a second peak."""
    grid = np.arange(t[0], t[-1], 0.01)
    signal = np.interp(grid, t, w)
    signal = (signal - signal.mean()) * np.hanning(len(grid))
    spectrum = np.abs(np.fft.rfft(signal, 4 * len(grid)))
    freq = np.fft.rfftfreq(4 * len(grid), 0.01)
    k = np.argmax(spectrum)
    far = (np.abs(freq - freq[k]) > 0.15) & (freq > 0.2) & (freq < 10)
    second = spectrum[far].max() / spectrum[k]
    best = None
    for phase in (0, np.pi / 2, np.pi, -np.pi / 2):     # the fit can start on the wrong side
        guess = (np.ptp(w) / 2, 0.02, 1 / freq[k], phase, w.mean())
        try:
            popt, pcov = curve_fit(swing, t, w, p0=guess, maxfev=5000)
        except RuntimeError:
            continue
        cost = np.sum((w - swing(t, *popt)) ** 2)
        if best is None or cost < best[0]:
            best = (cost, popt, np.sqrt(pcov[2, 2]))
    if best is None:
        raise SystemExit("The fit of the oscillation failed. Look at the recording.")
    return best[1], best[2], second


def inertia(m, d, T, L):
    return m * c.G * d**2 * T**2 / (16 * np.pi**2 * L)


def thread(info):
    """Mean d and L of a hanging, in m."""
    return ((info["d_top_mm"] + info["d_bottom_mm"]) / 2000,
            (info["L_left_mm"] + info["L_right_mm"]) / 2000)


def main(argv=None):
    a = c.start("E3", __doc__, argv)
    m = a.need("m")
    runs = a.runs()

    rods = [info for info, _ in runs if info["position"] == "rod"]
    if rods:
        r = rods[-1]
        d, L = thread(r)
        T = (r["frame_end"] - r["frame_start"]) / (r["fps"] * r["oscillations"])
        M, length, radius = r["rod_mass_g"] / 1e3, r["rod_length_mm"] / 1e3, r["rod_diameter_mm"] / 2e3
        ratio = inertia(M, d, T, L) / (M * (length**2 / 12 + radius**2 / 4))
        c.check(abs(ratio - 1) < 0.03, f"reference rod: measured / calculated = {ratio:.3f} (limit 3 %)")
    else:
        c.check(False, "no reference rod run. The method is not verified yet")

    results = {}
    figure, axes = c.plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    for ax, (position, (name, axis)) in zip(axes, AXES.items()):
        values, periods = [], []
        for info, base in runs:
            if info["position"] != position:
                continue
            log = c.read_csv(base + "_imu.csv")
            t, w = (log["t_ms"] - log["t_ms"][0]) / 1000, log[f"gyro_{axis}_deg_s"]
            fit, _, second = fit_period(t, w)
            if second > 0.2:
                c.check(False, f"{position}{info['repeat']}: second peak in the FFT ({second:.0%}), "
                               "the drone also swings sideways. Reject this run")
            d, L = thread(info)
            values.append(inertia(m, d, fit[2], L))
            periods.append(fit[2])
        if not values:
            c.check(False, f"position {position} was not measured")
            continue
        ax.plot(t, w, ".", ms=2, color="tab:gray", label="gyro, last release")
        ax.plot(t, swing(t, *fit), lw=1, color="tab:blue", label=f"fit, T = {fit[2]:.4f} s")
        ax.set_ylabel(f"{position}: rate [deg/s]")
        ax.legend(loc="upper right", fontsize=8)
        value, repeat_ci = c.mean_ci(values)
        # step 4: d, L and m are the same errors in every repeat, so add their part
        # (0.1 mm calipers in d, 1 mm in L, and the mass from E1)
        shared = value * np.sqrt((2 * 1e-4 / d) ** 2 + (1e-3 / L) ** 2 + a.relative_error("m") ** 2)
        a.save(name, value, np.hypot(np.nan_to_num(repeat_ci), shared), "kg m^2", len(values))
        results[name] = value
        print(f"            period {np.mean(periods):.4f} s, spread {np.ptp(periods) * 1000:.1f} ms")
    axes[-1].set_xlabel("time [s]")
    a.plot(figure, "fit")

    if len(results) == 3:
        x, y, z = results.values()
        c.check(x < y + z and y < x + z and z < x + y, "each inertia is smaller than the sum of the others")
        c.check(z > max(x, y), "I_zz is the largest")
    angles = {info["saved_at"]: info["photo_angle_deg"] for info, _ in runs if "photo_angle_deg" in info}
    if angles:
        angle = list(angles.values())[-1]
        arm = a.need("s_x") / 2 - a.need("x_CoG")
        z_cog = arm * np.tan(np.radians(angle))
        a.save("z_CoG", z_cog, arm * np.radians(0.5), "m", 1)       # 0.5 deg reading error
        c.check(abs(angle) < 10, f"hanging angle in A = {angle:.1f} deg (limit 10 deg)")


if __name__ == "__main__":
    main()
