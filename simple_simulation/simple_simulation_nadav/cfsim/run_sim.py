"""
Run one simulation from the command line.

Examples:
    python -m cfsim.run_sim
    python -m cfsim.run_sim --traj circle --mocap pos
    python -m cfsim.run_sim --traj step --truth        # controller sees the true state
"""
import argparse
import json
from pathlib import Path

from .params import SimConfig
from .simulator import run_simulation
from .plotting import plot_run, summary


def main():
    ap = argparse.ArgumentParser(description="Crazyflie 2.1 Brushless ODE (RK45) simulation")
    ap.add_argument("--traj", default="figure8", choices=["hover", "step", "circle", "figure8"])
    ap.add_argument("--duration", type=float, default=20.0)
    ap.add_argument("--mocap", default="pose", choices=["none", "pos", "pose"])
    ap.add_argument("--no-tof", action="store_true", help="turn off the height sensor")
    ap.add_argument("--truth", action="store_true", help="controller uses the TRUE state (no EKF in loop)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="results")
    a = ap.parse_args()

    cfg = SimConfig(duration=a.duration, trajectory=a.traj, mocap_mode=a.mocap,
                    use_tof=not a.no_tof, use_ekf_in_loop=not a.truth, seed=a.seed)
    res = run_simulation(cfg)

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    files = plot_run(res, out, tag=f"_{a.traj}_{a.mocap}")
    s = summary(res)
    (out / f"summary_{a.traj}_{a.mocap}.json").write_text(json.dumps(s, indent=2))
    print(json.dumps(s, indent=2))
    print("plots:", *files, sep="\n  ")


if __name__ == "__main__":
    main()
