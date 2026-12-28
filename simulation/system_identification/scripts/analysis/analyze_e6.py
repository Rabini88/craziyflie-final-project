"""E6. Yaw turns -> yaw torque coefficient k_M and rotor inertia J_m. Needs I_zz (E3).

Run: python analyze_e6.py --config CFB-A [--sim]
Method: regression of  I_zz d(omega_z)/dt = k_M S + J_m D + b,  one fit per flight.
"""
import numpy as np
from scipy.signal import butter, filtfilt

import common as c

DT, CUTOFF_HZ = 0.01, 15.0
SIGN = np.array([-1, 1, -1, 1])


def main(argv=None):
    a = c.start("E6", __doc__, argv)
    I_zz = a.need("I_zz")
    b_f, a_f = butter(2, CUTOFF_HZ * 2 * DT)
    fits, last = [], None
    for info, base in a.runs():
        if info["flight"] == 0:
            continue                                            # the trial flight
        motors, imu = c.read_csv(base + "_motors.csv"), c.read_csv(base + "_imu.csv")
        turning = np.char.startswith(motors["label"], "turn")
        t_m, t_i = motors["t_ms"] / 1000, imu["t_ms"] / 1000
        t = np.arange(t_m[turning][0], t_m[turning][-1], DT)
        omega = c.resample(t, t_m, c.fill(t_m, c.speeds(motors)))
        yaw_rate = np.interp(t, t_i, np.radians(imu["gyro_z_deg_s"]))
        omega = filtfilt(b_f, a_f, omega, axis=0)               # the same filter for both
        yaw_rate = filtfilt(b_f, a_f, yaw_rate)
        S = omega**2 @ SIGN
        D = np.gradient(omega, DT, axis=0) @ SIGN
        torque = I_zz * np.gradient(yaw_rate, DT)
        fit, _, r2 = c.least_squares(np.column_stack([S, D, np.ones_like(S)]), torque)
        fits.append(fit)
        print(f"  flight {info['flight']}: k_M = {fit[0]:.3e}, J_m = {fit[1]:.3e}, R^2 = {r2:.3f}")
        last = t - t[0], torque, np.column_stack([S, D, np.ones_like(S)]) @ fit
    if not fits:
        raise SystemExit("No flight except the trial flight.")
    fits = np.array(fits)
    # an error of I_zz goes directly into both results
    share = a.relative_error("I_zz")
    for name, values, unit in (("k_M", fits[:, 0], "N m s^2/rad^2"), ("J_m", fits[:, 1], "kg m^2")):
        value, ci = c.mean_ci(values)
        a.save(name, value, np.hypot(ci, share * value), unit, len(values))
    k_M = fits[:, 0].mean()
    c.check(len(fits) >= 3, f"{len(fits)} flights (the protocol asks for 3)")
    c.check(np.ptp(fits[:, 0]) < 0.1 * abs(k_M), "the flights agree within 10 %")
    c.check(0.8e-10 < k_M < 2.4e-10, "k_M is in the published range (negative: wrong motor order)")
    if "k_F" in a.params:
        ratio = k_M / a.need("k_F")
        c.check(0.002 < ratio < 0.012, f"k_M / k_F = {ratio:.4f} m (firmware 0.0057 m)")

    figure, ax = c.plt.subplots(figsize=(9, 3.8))
    ax.plot(last[0], 1000 * last[1], lw=1, color="tab:gray", label="I_zz x yaw acceleration (measured)")
    ax.plot(last[0], 1000 * last[2], lw=1, color="tab:blue", label="k_M S + J_m D + b (fit)")
    ax.set(xlabel="time [s]", ylabel="yaw torque [mN m]")
    ax.legend(fontsize=8)
    a.plot(figure, "torque")


if __name__ == "__main__":
    main()
