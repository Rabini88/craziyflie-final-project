"""
Experiments with the firmware EKF in the loop. Writes results/compare_results.md and plots.

  A  extPos vs extPose x {imu, model, model_full} predict, perfect model, nominal noise
  B  same, but the motor model is off (mass +5 %, thrust -8 %) and the props vibrate
  C  1 s mocap outage mid-flight: how far does each predict source drift?
  D  EKF starts with a 30 deg yaw error: how fast does extPos vs extPose fix it?

    python -m estimation.experiments.compare            (about a minute on 4 cores)
"""
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from estimation.experiments import cf_model as M
from estimation.experiments.run_sim import SimConfig, run, errors, plot

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
VIBRATION = M.IMUNoise(gyro_std_dps=2.0, acc_std_g=0.15)
MISMATCH = dict(mass_error=0.05, thrust_error=-0.08)
DROPOUT = (8.0, 9.0)


def scenarios():
    S = {}
    for mocap in ("extpos", "extpose"):
        for pred in ("imu", "model", "model_full"):
            S[f"A/{mocap}/{pred}"] = SimConfig(mocap=mocap, predict=pred)
            S[f"B/{mocap}/{pred}"] = SimConfig(mocap=mocap, predict=pred, imu=VIBRATION, **MISMATCH)
    for pred in ("imu", "model"):
        S[f"C/perfect/{pred}"] = SimConfig(predict=pred, mocap_dropout=DROPOUT)
        S[f"C/mismatch/{pred}"] = SimConfig(predict=pred, mocap_dropout=DROPOUT, **MISMATCH)
    for mocap in ("extpos", "extpose"):
        S[f"D/{mocap}"] = SimConfig(mocap=mocap, yaw_error_deg=30.0)
    return S


def _run(item):
    name, cfg = item
    H = run(cfg, verbose=False)
    H.pop("cfg")
    return name, H


def main():
    os.makedirs(OUT, exist_ok=True)
    S = scenarios()
    with ProcessPoolExecutor() as ex:
        R = dict(ex.map(_run, S.items()))
    for name, H in R.items():
        H["cfg"] = S[name]

    lines = ["# Firmware EKF experiments", "",
             "All runs: firmware `kalman_core.c` EKF + firmware `controller_lee.c`, closed loop "
             "(the controller flies on the EKF's estimate), figure-8 at 1 m, mocap 100 Hz, "
             "firmware default Q and R. Errors are EKF estimate minus truth, after takeoff.", ""]

    def table(prefix, title, note):
        lines.extend([f"## {title}", "", note, "",
                      "| mocap | predict | pos RMSE [mm] | vel RMSE [cm/s] | tilt RMSE [deg] | yaw RMSE [deg] | "
                      "tracking RMSE [mm] | inside 3 sigma |",
                      "|---|---|---|---|---|---|---|---|"])
        for name, H in R.items():
            if not name.startswith(prefix):
                continue
            m, c = H["metrics"], H["cfg"]
            lines.append(f"| {c.mocap} | {c.predict} | {m['pos_rmse_mm']:.2f} | {m['vel_rmse_cms']:.2f} | "
                         f"{m['tilt_rmse_deg']:.3f} | {m['yaw_rmse_deg']:.3f} | {m['tracking_rmse_mm']:.1f} | "
                         f"{100 * m['pos_within_3sigma']:.0f} % |")
        lines.append("")

    table("A/", "A. Perfect model, nominal IMU noise",
          "The motor model knows the true mass and thrust; only the motor lag differs from the commands.")
    table("B/", "B. Model mismatch + prop vibration",
          "The motor model has mass 5 % too high and thrust coefficient 8 % too low (e.g. battery sag), "
          "so it predicts about 12 % less acceleration than the drone really gets. "
          "IMU noise raised to 0.15 g / 2 deg/s to mimic prop vibration.")

    # C: drift during the outage
    lines.extend(["## C. 1 s mocap outage (t = 8 to 9 s, extPose)", "",
                  "| model | predict | max pos error in outage [mm] | max vel error in outage [cm/s] |",
                  "|---|---|---|---|"])
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(12, 4))
    for name, H in R.items():
        if not name.startswith("C/"):
            continue
        pe, ve, _, _ = errors(H)
        w = (H["t"] >= DROPOUT[0]) & (H["t"] <= DROPOUT[1] + 0.05)
        lines.append(f"| {name.split('/')[1]} | {H['cfg'].predict} | {1000 * np.linalg.norm(pe[w], axis=1).max():.1f} | "
                     f"{100 * np.linalg.norm(ve[w], axis=1).max():.1f} |")
        z = (H["t"] > 7.5) & (H["t"] < 10)
        ax[0].plot(H["t"][z], 1000 * np.linalg.norm(pe[z], axis=1), label=name[2:])
        ax[1].plot(H["t"][z], 1000 * np.abs(pe[z, 2]), label=name[2:])
    for a, ttl in zip(ax, ("|position error| [mm]", "|z error| [mm]")):
        a.axvspan(*DROPOUT, color="gray", alpha=0.15)
        a.set_title(ttl + " around the outage (grey)"); a.set_xlabel("t [s]"); a.legend(); a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "C_dropout.png"), dpi=110)
    lines.extend(["", "![outage](C_dropout.png)", ""])

    # D: yaw convergence
    lines.extend(["## D. Initial yaw error of 30 deg", "",
                  "| mocap | yaw error at t=1 s (still on ground) | at t=3 s (hover) | at t=8 s (figure-8) | final |",
                  "|---|---|---|---|---|"])
    fig, a = plt.subplots(figsize=(8, 4))
    for name, H in R.items():
        if not name.startswith("D/"):
            continue
        _, _, ye, _ = errors(H)
        at = lambda s: abs(ye[np.searchsorted(H["t"], s)])
        lines.append(f"| {H['cfg'].mocap} | {at(0.99):.1f} | {at(3):.1f} | {at(8):.1f} | {abs(ye[-1]):.2f} |")
        a.plot(H["t"], ye, label=H["cfg"].mocap)
    a.set_title("yaw error [deg], EKF initialised 30 deg off"); a.set_xlabel("t [s]"); a.grid(alpha=.3); a.legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "D_yaw_init.png"), dpi=110)
    lines.extend(["", "![yaw](D_yaw_init.png)", ""])

    for key in ("A/extpose/imu", "A/extpos/imu", "B/extpose/model", "A/extpose/model_full"):
        fn = key.replace("/", "_") + ".png"
        plot(R[key], title=f"{key}", path=os.path.join(OUT, fn))
        lines.append(f"![{key}]({fn})")

    with open(os.path.join(OUT, "compare_results.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
