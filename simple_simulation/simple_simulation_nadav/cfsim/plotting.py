"""
Plots of one simulation run. Same colors everywhere:
    reference (what we asked for) = gray dashed
    truth     (what really happened) = blue
    estimate  (what the EKF thinks)  = orange
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .dynamics import IDX_P, IDX_Q, IDX_F
from .rotations import quat_to_euler, rotation_angle_between

C_REF = "#8a8a8a"
C_TRUE = "#257de0"
C_EST = "#f47230"
C_MOTORS = ["#257de0", "#f47230", "#00b894", "#6a4ce2"]

plt.rcParams.update({
    "figure.dpi": 130, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.8,
    "lines.linewidth": 1.6, "font.size": 9, "axes.titlesize": 10,
    "legend.frameon": False,
})


def _euler(qs):
    return np.degrees(np.array([quat_to_euler(q) for q in qs]))


def plot_run(res, out_dir, tag=""):
    t = res["t"]
    X = res["x"]
    pos = X[:, IDX_P]
    ref = res["ref_pos"]
    est = res["est_pos"]
    files = []

    # ---- 1. position tracking ----
    fig, axs = plt.subplots(3, 1, figsize=(7, 6), sharex=True)
    for i, name in enumerate("xyz"):
        axs[i].plot(t, ref[:, i], "--", color=C_REF, label="reference")
        axs[i].plot(t, pos[:, i], color=C_TRUE, label="truth")
        axs[i].plot(t, est[:, i], color=C_EST, linewidth=1.0, label="EKF estimate")
        axs[i].set_ylabel(f"{name} [m]")
    axs[0].legend(loc="lower right", bbox_to_anchor=(1, 1.0), ncol=3)
    fig.suptitle("Position: reference vs truth vs EKF", x=0.08, ha="left")
    axs[-1].set_xlabel("time [s]")
    fig.tight_layout()
    files.append(_save(fig, out_dir, f"position{tag}.png"))

    # ---- 2. top view of the path ----
    fig, ax = plt.subplots(figsize=(5, 4.5))
    ax.plot(ref[:, 0], ref[:, 1], "--", color=C_REF, label="reference")
    ax.plot(pos[:, 0], pos[:, 1], color=C_TRUE, label="truth")
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Top view of the flight path")
    ax.legend(loc="upper right")
    fig.tight_layout()
    files.append(_save(fig, out_dir, f"top_view{tag}.png"))

    # ---- 3. attitude ----
    eu_t = _euler(X[:, IDX_Q])
    eu_e = _euler(res["est_q"])
    fig, axs = plt.subplots(3, 1, figsize=(7, 6), sharex=True)
    for i, name in enumerate(["roll", "pitch", "yaw"]):
        axs[i].plot(t, eu_t[:, i], color=C_TRUE, label="truth")
        axs[i].plot(t, eu_e[:, i], color=C_EST, linewidth=1.0, label="EKF estimate")
        axs[i].set_ylabel(f"{name} [deg]")
    axs[0].legend(loc="lower right", bbox_to_anchor=(1, 1.0), ncol=2)
    fig.suptitle("Attitude (Euler angles, only for plotting)", x=0.08, ha="left")
    axs[-1].set_xlabel("time [s]")
    fig.tight_layout()
    files.append(_save(fig, out_dir, f"attitude{tag}.png"))

    # ---- 4. motors ----
    fig, ax = plt.subplots(figsize=(7, 3))
    F = X[:, IDX_F]
    for i in range(4):
        ax.plot(t, F[:, i], color=C_MOTORS[i], linewidth=1.0, label=f"M{i+1}")
    ax.axhline(res["drone"].hover_thrust_per_motor, color=C_REF, linestyle="--", linewidth=1.0,
               label="hover thrust")
    ax.set_ylabel("motor thrust [N]")
    ax.set_xlabel("time [s]")
    ax.set_title("Thrust of each motor", loc="left")
    ax.legend(loc="lower right", bbox_to_anchor=(1, 1.0), ncol=5)
    fig.tight_layout()
    files.append(_save(fig, out_dir, f"motors{tag}.png"))

    # ---- 5. estimation error with 2-sigma band ----
    err = est - pos
    std = res["est_std"]
    fig, axs = plt.subplots(4, 1, figsize=(7, 7), sharex=True)
    for i, name in enumerate("xyz"):
        axs[i].fill_between(t, -2 * std[:, i] * 1000, 2 * std[:, i] * 1000, color=C_EST, alpha=0.15,
                            linewidth=0, label="EKF ±2σ")
        axs[i].plot(t, err[:, i] * 1000, color=C_EST, linewidth=0.9, label="error")
        axs[i].set_ylabel(f"{name} err [mm]")
        axs[i].set_ylim(-15, 15)
    att_err = np.degrees([rotation_angle_between(a, b) for a, b in zip(X[:, IDX_Q], res["est_q"])])
    axs[3].plot(t, att_err, color=C_EST, linewidth=0.9)
    axs[3].set_ylabel("att. err [deg]")
    axs[0].legend(loc="lower right", bbox_to_anchor=(1, 1.0), ncol=2)
    fig.suptitle("EKF error = estimate − truth", x=0.08, ha="left")
    axs[-1].set_xlabel("time [s]")
    fig.tight_layout()
    files.append(_save(fig, out_dir, f"ekf_error{tag}.png"))
    return files


def summary(res, t_from=4.0):
    """RMS numbers after takeoff."""
    t = res["t"]
    m = t >= t_from
    X = res["x"][m]
    track = res["x"][m][:, IDX_P] - res["ref_pos"][m]
    est = res["est_pos"][m] - X[:, IDX_P]
    att = np.degrees([rotation_angle_between(a, b) for a, b in zip(X[:, IDX_Q], res["est_q"][m])])
    yaw_err = np.degrees(np.array([quat_to_euler(q)[2] for q in res["est_q"][m]])
                         - np.array([quat_to_euler(q)[2] for q in X[:, IDX_Q]]))
    return {
        "tracking_rms_mm": float(np.sqrt(np.mean(np.sum(track**2, axis=1))) * 1000),
        "tracking_max_mm": float(np.max(np.linalg.norm(track, axis=1)) * 1000),
        "est_pos_rms_mm": float(np.sqrt(np.mean(np.sum(est**2, axis=1))) * 1000),
        "est_att_rms_deg": float(np.sqrt(np.mean(att**2))),
        "est_yaw_rms_deg": float(np.sqrt(np.mean(yaw_err**2))),
        "max_motor_N": float(np.max(res["x"][:, IDX_F])),
        "wall_time_s": float(res["wall_time"]),
    }


def _save(fig, out_dir, name):
    path = f"{out_dir}/{name}"
    fig.savefig(path)
    plt.close(fig)
    return path
