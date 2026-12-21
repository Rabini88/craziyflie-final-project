"""Draw the two explanation figures used in the report:
   1. the closed loop (block diagram)
   2. the motor layout seen from above

    python -m cfsim.diagrams
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch

INK = "#191919"
SUB = "#666666"
BLUE = "#257de0"
ORANGE = "#f47230"
GREEN = "#00b894"


def _box(ax, x, y, w, h, title, sub, color):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08",
                                fc=color + "18", ec=color, lw=1.6))
    ax.text(x + w / 2, y + h * 0.62, title, ha="center", va="center", fontsize=10, color=INK, weight="bold")
    ax.text(x + w / 2, y + h * 0.28, sub, ha="center", va="center", fontsize=8, color=SUB)


def _arrow(ax, p0, p1, label=None, label_xy=None, color=INK, rad=0.0):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="-|>", mutation_scale=12, lw=1.3, color=color,
                                 connectionstyle=f"arc3,rad={rad}"))
    if label:
        lx, ly = label_xy if label_xy else ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2 + 0.12)
        ax.text(lx, ly, label, ha="center", va="bottom", fontsize=8, color=SUB)


def closed_loop(path):
    fig, ax = plt.subplots(figsize=(10, 4.2))
    ax.set_xlim(0, 10.4)
    ax.set_ylim(0, 4.4)
    ax.axis("off")
    w, h = 1.7, 0.9
    y1 = 2.9
    _box(ax, 0.1, y1, w, h, "Trajectory", "p_d, v_d, a_d, ψ_d", SUB)
    _box(ax, 2.3, y1, w, h, "Position loop", "F_des → T, R_des", BLUE)
    _box(ax, 4.5, y1, w, h, "Attitude loop", "e_R, e_ω → τ", BLUE)
    _box(ax, 6.7, y1, w, h, "Mixer", "T, τ → f1..f4", BLUE)
    _box(ax, 8.6, y1, w, h, "Physics (ODE)", "RK45, 17 states", GREEN)
    y2 = 0.5
    _box(ax, 8.6, y2, w, h, "Sensors", "IMU, ToF, mocap", GREEN)
    _box(ax, 4.5, y2, w * 1.4, h, "EKF", "predict (IMU) + update", ORANGE)

    _arrow(ax, (1.8, y1 + h / 2), (2.3, y1 + h / 2))
    _arrow(ax, (4.0, y1 + h / 2), (4.5, y1 + h / 2))
    _arrow(ax, (6.2, y1 + h / 2), (6.7, y1 + h / 2))
    _arrow(ax, (8.4, y1 + h / 2), (8.6, y1 + h / 2))
    _arrow(ax, (9.45, y1), (9.45, y2 + h), "true state", (9.95, 1.95))
    _arrow(ax, (8.6, y2 + h / 2), (4.5 + w * 1.4, y2 + h / 2), "noisy readings", (7.6, y2 + h / 2 + 0.08))
    _arrow(ax, (4.5, y2 + h / 2), (3.15, y1), "p̂, v̂", (3.3, 1.7), color=ORANGE)
    _arrow(ax, (5.35, y2 + h), (5.35, y1), "q̂, gyro ω", (5.95, 2.1), color=ORANGE)
    ax.text(0.1, 4.25, "Closed loop: every 2 ms the controller runs once, then the ODE solver advances the physics",
            fontsize=10, color=INK, ha="left", va="top")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def motor_layout(path):
    fig, ax = plt.subplots(figsize=(5, 5))
    ax.set_xlim(-1.6, 1.6)
    ax.set_ylim(-1.6, 1.6)
    ax.set_aspect("equal")
    ax.axis("off")
    # world drawing: x (nose) points UP on the page, y (left) points LEFT
    motors = {"M1": (1, -1), "M2": (-1, -1), "M3": (-1, 1), "M4": (1, 1)}  # (x, y) body
    # consistent with the yaw row of the mixer (-k, +k, -k, +k): M1/M3 spin CCW, M2/M4 spin CW
    spin = {"M1": "CCW", "M2": "CW", "M3": "CCW", "M4": "CW"}
    for name, (x, y) in motors.items():
        px, py = -y, x            # page coords
        ax.plot([0, px * 0.8], [0, py * 0.8], color=INK, lw=4, solid_capstyle="round", zorder=1)
        c = BLUE if spin[name] == "CCW" else ORANGE
        ax.add_patch(Circle((px * 0.8, py * 0.8), 0.38, fc="white", ec=c, lw=1.6, zorder=2))
        ax.add_patch(Circle((px * 0.8, py * 0.8), 0.38, fc=c + "22", ec=c, lw=1.6, zorder=3))
        ax.text(px * 0.8, py * 0.8 + 0.06, name, ha="center", va="center", fontsize=11, weight="bold", color=INK, zorder=4)
        ax.text(px * 0.8, py * 0.8 - 0.17, spin[name] + "?", ha="center", va="center", fontsize=8, color=SUB, zorder=4)
    ax.add_patch(FancyBboxPatch((-0.25, -0.25), 0.5, 0.5, boxstyle="round,pad=0.02,rounding_size=0.08", fc="white", ec=INK, zorder=5))
    _arrow(ax, (0, 0), (0, 1.5), color=INK)
    ax.text(0.08, 1.45, "x (nose)", fontsize=9, color=INK)
    _arrow(ax, (0, 0), (-1.5, 0), color=INK)
    ax.text(-1.55, 0.08, "y (left)", fontsize=9, color=INK)
    ax.text(0, -1.55, "Seen from above. Spin directions marked '?' must be checked\nagainst the Bitcraze docs before use.",
            ha="center", fontsize=8, color=SUB)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    out = Path("results")
    out.mkdir(exist_ok=True)
    closed_loop(out / "closed_loop.png")
    motor_layout(out / "motor_layout.png")
    print("saved results/closed_loop.png and results/motor_layout.png")
