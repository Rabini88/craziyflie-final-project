"""E6. Yaw turns in hover: THE DRONE FLIES BY ITSELF. Needs the Flow deck.

Run:    python3 e6_yaw_flight.py --config CFB-A --flight 0 --angle 30   (trial flight)
        python3 e6_yaw_flight.py --config CFB-A --flight 1              (then 2 and 3)
        Server: crazyflies_flow.yaml
Output: *_motors.csv, *_imu.csv, *_att.csv, *_posvel.csv at 100 Hz, .json
Frames: body z up, positive yaw = left. Angles are radians in the code.
Stop:   see flight.py. Flight 0 is a trial and is not used by the analysis.
"""
import argparse
import math

import flight as fl
import sysid_link as sl

HEIGHT, HOVER_S = 1.0, 3.0              # m, s
TURN_S, PAUSE_S, CYCLES = 1.0, 0.5, 6
BOX = (0.3, 0.3, 0.3)                   # m


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--flight", required=True, type=int)
    parser.add_argument("--angle", type=float, default=60, help="turn angle in degrees")
    args = parser.parse_args(argv)
    if not 0 < args.angle <= 60:
        raise SystemExit("--angle must be between 0 and 60 degrees.")

    def manoeuvre(f):
        f.label("hover")
        f.watch(HOVER_S)
        for cycle in range(1, CYCLES + 1):
            f.label(f"turn{cycle}")
            for direction in (+1, -1):
                f.cf.goTo([0.0, 0.0, 0.0], direction * math.radians(args.angle), TURN_S, relative=True)
                f.watch(TURN_S + PAUSE_S)

    base = sl.run_base("E6", args.config, f"flight{args.flight}")
    link = sl.Link()
    rec = sl.Recorder(link, list(sl.TOPICS))
    status = fl.fly(link, rec, manoeuvre, HEIGHT, BOX)
    rec.save(base)
    sl.save_info(base, "E6", args.config, status, flight=args.flight, angle_deg=args.angle,
                 turn_s=TURN_S, cycles=CYCLES)


if __name__ == "__main__":
    sl.run_main(main)
