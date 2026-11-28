"""Command-line entry point: run a scenario, print a summary, plot it.

    python -m simple_simulation.run --list
    python -m simple_simulation.run flip --motors graefe --save plots/
    python -m simple_simulation.run figure8 --rates zero --save plots/ --no-show
"""
import argparse
import os
import sys

import numpy as np

from .params import crazyflie_brushless, lee_gains_scaled
from .sim import RATES, simulate
from .trajectories import SCENARIOS

# Categorical colours in fixed order (one per x/y/z axis or rotor M1..M4)
C = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]
INK, MUTED, GRID = "#1a1a19", "#6b6a65", "#e4e3de"


def to_display(p):
    """Convert z-down positions to (x, y, altitude) for plotting, so up is up.

    Inputs:  p : ndarray (3,) or (N, 3), positions [m], z-down inertial frame.
    Outputs: ndarray (N, 3): x [m], y [m], altitude [m] (= -z).
    """
    p = np.atleast_2d(p)
    return np.column_stack([p[:, 0], p[:, 1], -p[:, 2]])      # [Z-DOWN] altitude = -z


def plot(log, title, veh):
    """Draw the 2x3 summary figure.

    Inputs:
        log   : dict returned by sim.simulate (SI units, see its docstring).
        title : str, figure title.
        veh   : Vehicle (for the F_max line [N]).
    Outputs:
        matplotlib Figure. Panels: position vs desired [m], ||e_x|| [m] and ||e_R|| [-] (log scale),
        Psi [-], Omega vs Omega_d [rad/s], rotor thrusts [N], 3D path [m].
    Assumptions:
        Display only; no unit conversion except altitude = -z.
    """
    import matplotlib.pyplot as plt
    plt.rcParams.update({"axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED,
                         "ytick.color": MUTED, "axes.grid": True, "grid.color": GRID,
                         "axes.spines.top": False, "axes.spines.right": False,
                         "lines.linewidth": 1.6, "font.size": 9})
    t = log["t"]
    fig = plt.figure(figsize=(15, 8.5))
    fig.suptitle(title, color=INK, fontsize=11)

    ax = fig.add_subplot(2, 3, 1)
    p, pd = to_display(log["x"]), to_display(log["x_d"])
    for i, name in enumerate(["x", "y", "altitude"]):
        ax.plot(t, p[:, i], color=C[i], label=name)
        ax.plot(t, pd[:, i], color=C[i], ls="--", lw=1.0)
    ax.set(title="Position (solid) vs desired (dashed)", xlabel="t [s]", ylabel="[m]")
    ax.legend(frameon=False, loc="best")

    ax = fig.add_subplot(2, 3, 2)
    ax.semilogy(t, np.maximum(np.linalg.norm(log["ex"], axis=1), 1e-9), color=C[0], label="‖e_x‖ position [m]")
    ax.semilogy(t, np.maximum(np.linalg.norm(log["eR"], axis=1), 1e-9), color=C[1], label="‖e_R‖ attitude [–]")
    ax.set(title="Tracking errors, Lee (6), (10)", xlabel="t [s]")
    ax.legend(frameon=False, loc="best")

    ax = fig.add_subplot(2, 3, 3)
    ax.plot(t, log["psi"], color=C[0])
    for lvl, txt in ((1, "Ψ=1: Prop. 2 region (<90°)"), (2, "Ψ=2: upside down")):
        ax.axhline(lvl, color=MUTED, ls=":", lw=1)
        ax.text(t[-1], lvl, txt, ha="right", va="bottom", color=MUTED, fontsize=8)
    ax.set(title="Attitude error function Ψ, Lee (8)", xlabel="t [s]", ylim=(-0.05, 2.15))

    ax = fig.add_subplot(2, 3, 4)
    for i, name in enumerate(["Ω₁ (roll)", "Ω₂ (pitch)", "Ω₃ (yaw)"]):
        ax.plot(t, log["W"][:, i], color=C[i], label=name)
        ax.plot(t, log["Wd"][:, i], color=C[i], ls="--", lw=1.0)
    ax.set(title="Body rates Ω (solid) vs Ω_d (dashed), FRD", xlabel="t [s]", ylabel="[rad/s]")
    ax.legend(frameon=False, loc="best")

    ax = fig.add_subplot(2, 3, 5)
    for i in range(4):
        ax.plot(t, log["F_rotors"][:, i], color=C[i], label=f"M{i + 1}")
    ax.axhline(veh.F_max, color=MUTED, ls="--", lw=1)
    ax.text(t[0], veh.F_max, " F_max", va="bottom", color=MUTED, fontsize=8)
    ax.axhline(0, color=MUTED, lw=0.8)
    ax.set(title="Rotor thrusts", xlabel="t [s]", ylabel="[N]")
    ax.legend(frameon=True, edgecolor="none", ncol=2, loc="best", framealpha=0.85)

    ax = fig.add_subplot(2, 3, 6, projection="3d")
    ax.plot(*pd.T, color=MUTED, ls="--", lw=1.0, label="desired")
    ax.plot(*p.T, color=C[0], label="actual")
    ax.scatter(*p[0], color=C[0], s=30)
    ax.set(title="3D path", xlabel="x [m]", ylabel="y [m]", zlabel="altitude [m]")
    ax.legend(frameon=False, loc="best")

    fig.tight_layout()
    return fig


def main(argv=None):
    """CLI entry point.

    Inputs:
        argv : list of str or None (None -> sys.argv). See --help for options.
    Outputs:
        int exit code (0 on success). Prints a one-line summary; optionally saves
        <DIR>/<scenario>_<motors>_<rates>.png and/or opens a window.
    Assumptions:
        Without $DISPLAY (or without tkinter) plots can only be saved (--save).
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", nargs="?", choices=sorted(SCENARIOS))
    ap.add_argument("--motors", choices=["ideal", "graefe"], default="ideal")
    ap.add_argument("--rates", choices=sorted(RATES), default="fd",
                    help="Omega_d source: finite differences (fd) or none (zero)")
    ap.add_argument("--no-guards", action="store_true", help="Graefe Table II values without guards")
    ap.add_argument("--save", metavar="DIR", help="save PNG into DIR")
    ap.add_argument("--no-show", action="store_true", help="don't open a window")
    ap.add_argument("--list", action="store_true", help="list scenarios")
    a = ap.parse_args(argv)

    if a.list or not a.scenario:
        for k, sc in SCENARIOS.items():
            print(f"{k:10s} {sc.duration:5.1f} s  {sc.description}")
        return 0

    import matplotlib
    if a.no_show or not os.environ.get("DISPLAY"):
        matplotlib.use("Agg")
    veh = crazyflie_brushless(guards=not a.no_guards)
    gains = lee_gains_scaled(veh)
    log = simulate(SCENARIOS[a.scenario], veh=veh, gains=gains, motor_mode=a.motors, rates=a.rates)

    e = np.linalg.norm(log["ex"], axis=1)
    below = np.flatnonzero(log["psi"] < 1)
    print(f"{a.scenario}: motors={a.motors} rates={a.rates}  final |e_x| = {e[-1]:.4f} m, "
          f"max |e_x| = {e.max():.3f} m, Psi<1 from t = "
          f"{log['t'][below[0]] if below.size else float('nan'):.3f} s")

    fig = plot(log, f"{a.scenario} — motors: {a.motors}, Ω_d: {a.rates}  "
                    f"(kx={gains.kx:.3g}, kv={gains.kv:.3g}, kR={gains.kR:.3g}, kΩ={gains.kW:.3g})", veh)
    if a.save:
        os.makedirs(a.save, exist_ok=True)
        path = os.path.join(a.save, f"{a.scenario}_{a.motors}_{a.rates}.png")
        fig.savefig(path, dpi=110)
        print("saved", path)
    if not (a.no_show or matplotlib.get_backend().lower() == "agg"):
        import matplotlib.pyplot as plt
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
