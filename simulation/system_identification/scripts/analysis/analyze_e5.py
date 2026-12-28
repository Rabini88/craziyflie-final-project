"""E5. Speed steps -> motor time constant tau_m. Needs c_0, c_1 (E4).

Run: python analyze_e5.py --config CFB-A [--sim]
Method: cut a window around every step of the LOGGED PWM and fit t0 and tau_m, twice:

1. As in the protocol:  Omega(t) = O_ss + (O_0 - O_ss) exp(-(t - t0) / tau)
   Saved as tau_m_simple.
2. With the logged battery voltage. When the motors speed up, they pull the voltage
   down, so the target speed drops while the motor is still on its way. The plain
   exponential then looks faster than the motor is (8 % in our simulation). Here the
   target follows c_0 + c_1 V_m(t). Saved as tau_m, and used by the simulator.
"""
import numpy as np
from scipy.optimize import curve_fit
from scipy.signal import lfilter

import common as c

BEFORE, AFTER = 0.1, 0.5        # s
GRID = np.arange(-BEFORE, AFTER + 0.02, 0.001)


def simple(t, o_0, o_ss, t0, tau):
    return np.where(t < t0, o_0, o_ss + (o_0 - o_ss) * np.exp(-np.clip(t - t0, 0, None) / tau))


def with_voltage(shape):
    """Build the model whose target is o_ss * shape(t) after the step."""
    def model(t, o_0, o_ss, t0, tau):
        after = np.clip((GRID - t0) / 0.001 + 0.5, 0, 1)        # 0 before the step, 1 after it
        target = o_0 * (1 - after) + o_ss * shape * after
        a = np.exp(-0.001 / tau)
        omega, _ = lfilter([1 - a], [1, -a], target, zi=[a * o_0])
        return np.interp(t, GRID, omega)
    return model


def main(argv=None):
    a = c.start("E5", __doc__, argv)
    c_0, c_1 = a.need("c_0"), a.need("c_1")
    rows, curves, failed = [], [], 0        # rows: series, motor, up?, simple tau, tau
    for series, (info, base) in enumerate(a.runs()):
        log = c.read_csv(base + "_motors.csv")
        t, omega, volts = log["t_ms"] / 1000, c.speeds(log), log["vbat_mV"] / 1000
        for motor in range(4):
            pwm = log[f"pwm{motor + 1}"]
            for k in np.where(np.diff(pwm) != 0)[0] + 1:
                if {pwm[k - 1], pwm[k]} != {info["low"], info["high"]}:
                    continue                                    # start and stop of the motors
                window = (t > t[k] - BEFORE) & (t < t[k] + AFTER) & np.isfinite(omega[:, motor])
                x, y = t[window] - t[k], omega[window, motor]
                if len(x) < 40:
                    continue                                    # too many lost samples, or the end
                guess = [y[x < 0].mean(), y[x > 0.35].mean(), -0.005, 0.05]
                bounds = ([0, 0, -0.03, 0.005], [5000, 5000, 0.03, 0.3])
                target = c_0 + c_1 * pwm[k] / 65535 * np.interp(GRID, t - t[k], volts)
                model = with_voltage(target / target[GRID > 0.35].mean())
                try:
                    plain, _ = curve_fit(simple, x, y, p0=guess, bounds=bounds)
                    full, _ = curve_fit(model, x, y, p0=plain, bounds=bounds)
                except RuntimeError:
                    failed += 1
                    continue
                up = pwm[k] > pwm[k - 1]
                rows.append((series, motor, up, plain[3], full[3]))
                curves.append((up, x - full[2], (y - full[0]) / (full[1] - full[0])))
    if len(rows) < 10:
        raise SystemExit("Fewer than 10 usable steps. Look at the recording.")
    rows = np.array(rows, float)
    up = rows[:, 2] == 1
    # one mean per series and motor: steps of the same motor are not independent
    groups = [(rows[:, 0] == s) & (rows[:, 1] == m) for s in set(rows[:, 0]) for m in range(4)]
    groups = [g for g in groups if g.any()]

    def save(name, column, choose):
        parts = [rows[g & choose, column].mean() for g in groups if (g & choose).any()]
        a.save(name, *c.mean_ci(parts), "s", (choose).sum())
        return np.mean(parts)
    everything = np.ones(len(rows), bool)
    tau = save("tau_m", 4, everything)
    tau_up, tau_down = save("tau_m_up", 4, up), save("tau_m_down", 4, ~up)
    tau_simple = save("tau_m_simple", 3, everything)
    print(f"            spread of single steps {rows[:, 4].std(ddof=1) * 1000:.1f} ms, failed fits {failed}")
    c.check(abs(tau_up / tau_down - 1) < 0.15,
            f"tau up / tau down = {tau_up / tau_down:.2f} (keep both values if far from 1)")
    c.check(abs(tau_simple / tau - 1) < 0.15,
            f"the voltage changes the result by {tau / tau_simple - 1:+.1%} against the plain exponential")
    c.check(0.03 < tau < 0.1, "tau_m is near the published 50 to 65 ms")

    figure, ax = c.plt.subplots(figsize=(7, 4))
    for direction, color in ((True, "tab:blue"), (False, "tab:orange")):
        points = [(x, y) for d, x, y in curves if d == direction]
        if points:
            x, y = (np.concatenate(k) for k in zip(*points))
            ax.plot(x * 1000, y, ".", ms=2, alpha=0.4, color=color, label="steps up" if direction else "steps down")
    x = np.linspace(-0.1, 0.5, 300)
    ax.plot(x * 1000, simple(x, 0, 1, 0, tau), "k-", lw=1.2,
            label=f"tau_m = {tau * 1000:.1f} ms at constant voltage")
    ax.set(xlabel="time after the step [ms]", ylabel="part of the speed change")
    ax.legend()
    a.plot(figure, "steps")


if __name__ == "__main__":
    main()
