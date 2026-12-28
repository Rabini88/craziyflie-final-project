"""E8. How well does the identified model predict real flights?

Run: python analyze_e8.py --config CFB-A [--sim]      (needs PyBullet)
1. Hover: is 4 k_F Omega^2 = m g ?
2. Replay: PyBullet gets the MEASURED rotor speeds, starts from the measured state,
   and predicts the next 0.2 s, again and again (as Graefe et al.). No controller is
   involved, so this tests only our model.
3. Closed loop: if the same test was simulated with run_sim.py E8 --config <same>,
   both paths are drawn together. The simulated controller is not the firmware's, so
   this shows the whole gap and not only the model error.
"""
import numpy as np
from scipy.signal import butter, filtfilt
from scipy.spatial.transform import Rotation

import common as c

c.add_simulation_path()
import cfb_world                                    # noqa: E402
from cfb_params import load_params                  # noqa: E402

DT, STEPS = 0.001, 200              # 0.2 s in steps of 1 ms
EVERY = 0.1                         # s, a new prediction starts


def load(base):
    logs = {k: c.read_csv(f"{base}_{k}.csv") for k in ("motors", "imu", "att", "posvel")}
    motors = logs["motors"]
    keep = ~np.isin(motors["label"], ["", "takeoff", "land"])
    t = np.arange(motors["t_ms"][keep][0] / 1000, motors["t_ms"][keep][-1] / 1000, DT)
    time = {k: v["t_ms"] / 1000 for k, v in logs.items()}
    b_f, a_f = butter(2, 20 * 2 * DT)

    def smooth(name, values):
        return filtfilt(b_f, a_f, c.resample(t, time[name], values), axis=0)
    omega = smooth("motors", c.fill(time["motors"], c.speeds(motors)))
    q = smooth("att", np.column_stack([logs["att"][k] for k in ("qx", "qy", "qz", "qw")]))
    return {"t": t - t[0], "omega": omega, "omega_dot": np.gradient(omega, DT, axis=0),
            "x": smooth("posvel", np.column_stack([logs["posvel"][k + "_m"] for k in "xyz"])),
            "v": smooth("posvel", np.column_stack([logs["posvel"][f"v{k}_m_s"] for k in "xyz"])),
            "q": q / np.linalg.norm(q, axis=1, keepdims=True),
            "w": smooth("imu", np.radians(np.column_stack([logs["imu"][f"gyro_{k}_deg_s"] for k in "xyz"])))}


def prediction_errors(params, f):
    """End errors of all 0.2 s predictions: position [mm], velocity [m/s], angle [deg], rate [deg/s].

    Output: errors of the model, and errors of "nothing changes" for comparison.
    """
    model, naive = [], []
    for i in range(0, len(f["t"]) - STEPS - 1, round(EVERY / DT)):
        part, j = slice(i, i + STEPS), i + STEPS
        x, v, q, w = cfb_world.replay(params, f["x"][i], f["v"][i], f["q"][i], f["w"][i],
                                      f["omega"][part], f["omega_dot"][part], DT)
        turn = (Rotation.from_quat(f["q"][j]).inv() * Rotation.from_quat(q[-1])).magnitude()
        still = (Rotation.from_quat(f["q"][j]).inv() * Rotation.from_quat(f["q"][i])).magnitude()
        model.append([1000 * np.linalg.norm(x[-1] - f["x"][j]), np.linalg.norm(v[-1] - f["v"][j]),
                      np.degrees(turn), np.degrees(np.linalg.norm(w[-1] - f["w"][j]))])
        naive.append([1000 * np.linalg.norm(f["x"][i] + f["v"][i] * 0.2 - f["x"][j]),
                      np.linalg.norm(f["v"][i] - f["v"][j]), np.degrees(still),
                      np.degrees(np.linalg.norm(f["w"][i] - f["w"][j]))])
    rms = lambda e: np.sqrt(np.mean(np.square(e), axis=0))      # noqa: E731
    return rms(model), rms(naive)


def main(argv=None):
    a = c.start("E8", __doc__, argv)
    params = load_params(a.path)
    report = {}
    for info, base in a.runs():
        f, test = load(base), info["test"]
        if test == "hover":
            thrust = params.k_F * np.sum(f["omega"] ** 2, axis=1).mean()
            ratio = thrust / (params.m * c.G)
            report["hover_thrust_over_weight"] = ratio
            c.check(abs(ratio - 1) < 0.05, f"hover: thrust / weight = {ratio:.3f}")
        model, naive = prediction_errors(params, f)
        report[test] = dict(zip(("position_mm", "velocity_m_s", "angle_deg", "rate_deg_s"), model.round(4)))
        print(f"  {test:7s} error after 0.2 s: " + ", ".join(
            f"{e:.3g} {unit} (without a model {n:.3g})" for e, n, unit in
            zip(model, naive, ("mm", "m/s", "deg", "deg/s"))))

        figure, axes = c.plt.subplots(2, 2, figsize=(10, 6), sharex=True)
        yaw = np.degrees(np.unwrap(Rotation.from_quat(f["q"]).as_euler("ZYX")[:, 0]))
        axes[1, 1].plot(f["t"], yaw, color="tab:gray")
        for ax, k in zip(axes.flat, range(3)):
            ax.plot(f["t"], f["x"][:, k], color="tab:gray", label="simulated flight" if a.sim else "real flight")
            ax.set_ylabel("xyz"[k] + " [m]")
        axes[1, 1].set_ylabel("yaw [deg]")
        twin = None if a.sim else next(iter(sorted(
            (c.ROOT / "data_sim").glob(f"E8_{a.config}_*_{test}.json"))), None)
        if twin:
            s = load(str(twin)[:-5])
            for ax, k in zip(axes.flat, range(3)):
                ax.plot(s["t"], s["x"][:, k] - s["x"][0, k] + f["x"][0, k], "--", color="tab:blue",
                        label="PyBullet, same commands")
            axes[1, 1].plot(s["t"], np.degrees(np.unwrap(
                Rotation.from_quat(s["q"]).as_euler("ZYX")[:, 0])), "--", color="tab:blue")
        axes[0, 0].legend(fontsize=8)
        for ax, least in zip(axes.flat, (0.1, 0.1, 0.1, 5)):    # do not zoom into the noise
            low, high = ax.get_ylim()
            extra = max(0, least - (high - low)) / 2
            ax.set_ylim(low - extra, high + extra)
        for ax in axes[1]:
            ax.set_xlabel("time [s]")
        a.plot(figure, test)
    (a.out_dir / "E8_report.json").write_text(c.json.dumps(report, indent=2, default=float), encoding="utf-8")


if __name__ == "__main__":
    main()
