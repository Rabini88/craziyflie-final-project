"""E8. Validation flights: the data that the simulation must predict. THE DRONE FLIES.

Run:    python3 e8_validation.py --config CFB-A --test hover    (then step_x, step_z, yaw)
        --test estimation: the estimation team's flight (protocol E8), fly it twice:
        hover 60 s, steps in x, y, z, a slow 90 deg yaw turn, slow passes at 1.0 and 0.5 m
        Server: crazyflies_arena.yaml on the flight day, crazyflies_flow.yaml in the lab
Output: *_motors.csv, *_imu.csv, *_att.csv, *_posvel.csv (and *_flow.csv with the Flow deck)
        at 100 Hz, .json. On the flight day also run `ros2 bag record /poses` (mocap truth).
A "step" is a goTo of 0.5 m in 1 s, so it is a fast smooth move and not a jump.
"""
import argparse
import math

import flight as fl
import sysid_link as sl

HEIGHT, REPEATS = 1.0, 5
STEP_M, STEP_S, WAIT_S = 0.5, 1.0, 2.0
YAW = math.radians(60)
MOVES = {"step_x": ([STEP_M, 0.0, 0.0], 0.0), "step_z": ([0.0, 0.0, STEP_M], 0.0),
         "yaw": ([0.0, 0.0, 0.0], YAW)}
# Estimation flight: (label, relative goal [m], yaw [rad], duration [s], wait after [s]).
# Slow moves (0.2 m/s passes) so the estimate is tested without the fast steps above.
# Every move stays inside the safety box (0.8, 0.5, 0.8) m.
ESTIMATION = [
    *[(f"step_{a}_{n}", [s * d * (a == "x"), s * d * (a == "y"), s * d * (a == "z")], 0.0, 1.0, 2.0)
      for a, d in (("x", 0.5), ("y", 0.3), ("z", 0.5)) for n, s in (("go", 1), ("return", -1))],
    ("yaw_go", [0.0, 0.0, 0.0], math.radians(90), 6.0, 2.0),
    ("yaw_return", [0.0, 0.0, 0.0], -math.radians(90), 6.0, 2.0),
    ("pass_1.0m_go", [0.6, 0.0, 0.0], 0.0, 3.0, 1.0),
    ("pass_1.0m_return", [-0.6, 0.0, 0.0], 0.0, 3.0, 1.0),
    ("down_to_0.5m", [0.0, 0.0, -0.5], 0.0, 2.5, 1.5),
    ("pass_0.5m_go", [0.6, 0.0, 0.0], 0.0, 3.0, 1.0),
    ("pass_0.5m_return", [-0.6, 0.0, 0.0], 0.0, 3.0, 1.0),
    ("up_to_1.0m", [0.0, 0.0, 0.5], 0.0, 2.5, 1.5),
]


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--test", required=True, choices=["hover", *MOVES, "estimation"])
    args = parser.parse_args(argv)

    def manoeuvre(f):
        f.label("hover")
        f.watch({"hover": 30.0, "estimation": 60.0}.get(args.test, 3.0))
        if args.test == "hover":
            return
        if args.test == "estimation":
            for label, goal, yaw, duration, wait in ESTIMATION:
                f.label(label)
                f.cf.goTo(goal, yaw, duration, relative=True)
                f.watch(duration + wait)
            return
        goal, yaw = MOVES[args.test]
        for repeat in range(1, REPEATS + 1):
            for name, sign in (("go", 1), ("return", -1)):
                f.label(f"{name}{repeat}")
                f.cf.goTo([sign * g for g in goal], sign * yaw, STEP_S, relative=True)
                f.watch(STEP_S + WAIT_S)

    base = sl.run_base("E8", args.config, args.test)
    link = sl.Link()
    rec = sl.Recorder(link, list(sl.TOPICS))
    status = fl.fly(link, rec, manoeuvre, HEIGHT, (0.8, 0.5, 0.8))
    rec.save(base)
    sl.save_info(base, "E8", args.config, status, test=args.test, step_s=STEP_S)


if __name__ == "__main__":
    sl.run_main(main)
