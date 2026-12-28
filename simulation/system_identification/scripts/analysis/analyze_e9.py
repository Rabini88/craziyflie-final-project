"""E9. IMU at rest -> noise (standard deviation), bias and Allan deviation.

Run: python analyze_e9.py --config CFB-A [--sim]
The bias of the accelerometer includes a small tilt of the table: 1 deg gives 0.17 m/s^2.
"""
import numpy as np

import common as c


def allan(x, dt):
    """Allan deviation of a signal. Returns averaging times [s] and deviations."""
    total = np.concatenate([[0], np.cumsum(x)]) * dt
    sizes = np.unique(np.logspace(0, np.log10(len(x) // 9), 40).astype(int))
    dev = [np.sqrt(np.mean((total[2 * n:] - 2 * total[n:-n] + total[:-2 * n]) ** 2) / 2) / (n * dt)
           for n in sizes]
    return sizes * dt, np.array(dev)


def main(argv=None):
    a = c.start("E9", __doc__, argv)
    _, base = a.runs()[-1]
    log = c.read_csv(base + "_imu.csv")
    rest = log["label"] == "rest"
    t = log["t_ms"][rest] / 1000
    grid = np.arange(t[0], t[-1], 0.01)
    c.check(t[-1] - t[0] > 1740, f"{(t[-1] - t[0]) / 60:.1f} min recorded (the protocol asks for 30)")
    figure, axes = c.plt.subplots(1, 2, figsize=(9, 3.8))
    for ax, sensor, columns, factor, unit in (
            (axes[0], "gyro", "gyro_{}_deg_s", np.pi / 180, "rad/s"),
            (axes[1], "acc", "acc_{}_g", c.G, "m/s^2")):
        for axis in "xyz":
            x = log[columns.format(axis)][rest] * factor
            gravity = c.G if (sensor, axis) == ("acc", "z") else 0
            a.save(f"{sensor}_{axis}_noise", x.std(ddof=1), 0, unit, len(x))
            a.save(f"{sensor}_{axis}_bias", x.mean() - gravity, 0, unit, len(x))
            ax.loglog(*allan(np.interp(grid, t, x), 0.01), label=axis)
        ax.set(xlabel="averaging time [s]", ylabel=f"Allan deviation [{unit}]", title=sensor)
        ax.legend()
    a.plot(figure, "allan")


if __name__ == "__main__":
    main()
