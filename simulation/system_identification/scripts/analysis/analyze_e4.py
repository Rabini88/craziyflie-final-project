"""E4. Scale readings and motor log -> k_F, c_0, c_1 and f_max.

Run: python analyze_e4.py --config CFB-A [--sim]
Model: F = k_F (sum of Omega^2),   Omega = c_0 + c_1 (PWM / 65535) V_bat
"""
import numpy as np

import common as c


def main(argv=None):
    a = c.start("E4", __doc__, argv)
    sweeps, maxima = [], []
    for info, base in a.runs():
        level = c.read_csv(base + "_levels.csv")
        level["F"] = c.G * (level["R_g"] - level["R0_g"]) / 1000
        level["omega"] = c.speeds(level)
        level["S"] = np.sum(level["omega"] ** 2, axis=1)
        level["V_m"] = np.column_stack([level[f"pwm{i}"] for i in range(1, 5)]) / 65535 \
            * level["vbat_mV"][:, None] / 1000
        (maxima if info["sweep"] == "max" else sweeps).append(level)
    if not sweeps:
        raise SystemExit("There are only maximum-thrust runs. Record the up and down sweeps.")
    c.check(len(sweeps) >= 3, f"{len(sweeps)} sweeps (the protocol asks for up, down, up)")

    S, F = (np.concatenate([s[k] for s in sweeps]) for k in ("S", "F"))
    k_F = S @ F / (S @ S)                                       # line through the origin
    each = [s["S"] @ s["F"] / (s["S"] @ s["S"]) for s in sweeps]
    a.save("k_F", k_F, c.mean_ci(each)[1], "N s^2/rad^2", len(each))
    residual = F - k_F * S
    r2 = 1 - residual @ residual / np.sum((F - F.mean()) ** 2)
    c.check(r2 > 0.99, f"thrust fit R^2 = {r2:.5f} (expected above 0.99)")
    curve = np.linalg.lstsq(np.column_stack([np.sqrt(S / 4), S / 4]), F, rcond=None)[0]
    hover = np.sqrt(0.04 * c.G / 4 / k_F)
    difference = (curve[0] * hover + curve[1] * hover**2) / (4 * k_F * hover**2) - 1
    c.check(abs(difference) < 0.03, f"a second-order polynomial differs by {difference:+.1%} at hover (limit 3 %)")

    omega = np.concatenate([s["omega"].ravel() for s in sweeps])
    V_m = np.concatenate([s["V_m"].ravel() for s in sweeps])
    (c_0, c_1), ci, r2 = c.least_squares(np.column_stack([np.ones_like(V_m), V_m]), omega)
    a.save("c_0", c_0, ci[0], "rad/s", len(V_m))
    a.save("c_1", c_1, ci[1], "rad/(s V)", len(V_m))
    c.check(r2 > 0.99, f"speed map R^2 = {r2:.5f}, valid for V_m = {V_m.min():.2f} to {V_m.max():.2f} V")

    all_omega = np.concatenate([s["omega"] for s in sweeps])
    spread = np.nanmean(all_omega / np.nanmean(all_omega, axis=1, keepdims=True), axis=0) - 1
    c.check(np.all(np.abs(spread) < 0.03), "motor speeds against the mean: "
            + ", ".join(f"M{i + 1} {s:+.1%}" for i, s in enumerate(spread)) + " (limit 3 %)")
    if maxima:
        value, ci = c.mean_ci(np.concatenate([m["F"] for m in maxima]) / 4)
        a.save("f_max", value, ci, "N", sum(len(m["F"]) for m in maxima))
        c.check(value < 0.32, "f_max is at most about 0.3 N (datasheet)")
    else:
        c.check(False, "no --sweep max run, so no f_max")
    T, P = sweeps[0]["temp_C"][0] + 273.15, sweeps[0]["pressure_hPa"][0] * 100
    a.save("rho_lab", P / (287.05 * T), 0, "kg/m^3", 1)

    figure, axes = c.plt.subplots(1, 3, figsize=(12, 3.8))
    for number, s in enumerate(sweeps, start=1):
        axes[0].plot(s["S"], s["F"], "o", ms=4, label=f"sweep {number}, {s['sweep'][0]}")
        axes[1].plot(s["S"], 1000 * (s["F"] - k_F * s["S"]), "o", ms=4)
        axes[2].plot(s["V_m"].ravel(), s["omega"].ravel(), "o", ms=3)
    line = np.array([0, S.max()])
    axes[0].plot(line, k_F * line, "k-", lw=1, label="fit")
    axes[1].axhline(0, color="k", lw=1)
    volts = np.array([V_m.min(), V_m.max()])
    axes[2].plot(volts, c_0 + c_1 * volts, "k-", lw=1)
    axes[0].set(xlabel="sum of Omega^2 [rad^2/s^2]", ylabel="total thrust [N]")
    axes[1].set(xlabel="sum of Omega^2 [rad^2/s^2]", ylabel="thrust residual [mN]")
    axes[2].set(xlabel="V_m [V]", ylabel="Omega [rad/s]")
    axes[0].legend(fontsize=8)
    a.plot(figure, "fits")


if __name__ == "__main__":
    main()
