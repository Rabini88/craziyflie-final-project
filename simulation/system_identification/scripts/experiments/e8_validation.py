"""E8. Validation flights: the data that the simulation must predict. THE DRONE FLIES.

Run:    python3 e8_validation.py --config CFB-A --test hover    (then step_x, step_z, yaw)
        Server: crazyflies_arena.yaml on the flight day, crazyflies_flow.yaml in the lab
Output: *_motors.csv, *_imu.csv, *_att.csv, *_posvel.csv at 100 Hz, .json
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


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--test", required=True, choices=["hover", *MOVES])
    args = parser.parse_args(argv)

    def manoeuvre(f):
        f.label("hover")
        f.watch(30.0 if args.test == "hover" else 3.0)
        if args.test == "hover":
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
