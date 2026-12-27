"""
extPos vs extPose: fly the same trajectory with both mocap modes
(and once with no mocap at all) and compare the EKF errors.

    python -m cfsim.compare_mocap_modes
"""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .params import SimConfig, SensorParams
from .simulator import run_simulation
from .plotting import summary, C_TRUE, C_EST
from .rotations import quat_to_euler
from .dynamics import IDX_Q


def main(out_dir="results", traj="figure8", duration=20.0):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    # a small gyro bias makes the yaw drift visible, like on a real IMU
    sens = SensorParams(gyro_bias=np.array([0.0, 0.0, 0.01]))
    rows, runs = {}, {}
    for mode in ["pos", "pose"]:
        cfg = SimConfig(duration=duration, trajectory=traj, mocap_mode=mode, seed=1)
        res = run_simulation(cfg, sensors=sens)
        runs[mode] = res
        rows[mode] = summary(res)

    fig, ax = plt.subplots(figsize=(7, 3))
    for mode, color in [("pos", C_EST), ("pose", C_TRUE)]:
        r = runs[mode]
        yaw_e = np.degrees([quat_to_euler(q)[2] for q in r["est_q"]])
        yaw_t = np.degrees([quat_to_euler(q)[2] for q in r["x"][:, IDX_Q]])
        ax.plot(r["t"], yaw_e - yaw_t, color=color, label=f"ext{mode.capitalize()}")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("yaw error [deg]")
    ax.set_title("Yaw estimation error with a 0.01 rad/s gyro bias")
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(out / "compare_yaw_error.png")
    plt.close(fig)

    (out / "compare_mocap_modes.json").write_text(json.dumps(rows, indent=2))
    print(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
