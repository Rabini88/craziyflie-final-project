"""E7, option B. Straight passes at constant speed, for the air drag. THE DRONE FLIES.

Run:    python3 e7_drag_flight.py --config CFB-A --axis x      (then y, z)
        Server: crazyflies_arena.yaml (motion capture)
Output: *_motors.csv, *_imu.csv, *_att.csv, *_posvel.csv at 100 Hz, .json
Space:  the drone starts in the MIDDLE of the pass and needs --length plus 0.5 m on
        each side. Vertical passes go from 0.6 m up to 0.6 m + the length.
Each pass speeds up smoothly, keeps its speed, and brakes. The passes are uploaded
trajectories, so the drone does not depend on the radio while it flies one.
"""
import argparse
from types import SimpleNamespace

import flight as fl
import sysid_link as sl

SPEEDS = {"x": [0.5, 1.0, 1.5], "y": [0.5, 1.0, 1.5], "z": [0.5, 1.0]}     # m/s
LENGTH = {"x": 3.0, "y": 3.0, "z": 1.4}                                    # m
REPEATS, PAUSE_S, MAX_ACC = 3, 1.0, 2.0                                    # -, s, m/s^2
AXES = "xyz"


def make_pass(axis, length, speed):
    """Build the pass as 3 polynomial pieces: speed up, constant speed, brake.

    Input: axis "x"/"y"/"z", length [m], speed [m/s].
    Output: object with .polynomials, as crazyflie_py uploads it, and .duration [s].
    Speed-up: v(s) = V (10 s^3 - 15 s^4 + 6 s^5), s = t/T, so the distance is V T / 2.
    """
    ramp = max(0.6, 1.875 * speed / MAX_ACC)       # 1.875 V/T is the highest acceleration
    cruise = (length - speed * ramp) / speed
    if cruise < 0.4:
        raise SystemExit(f"{length} m is too short for {speed} m/s.")
    half = speed * ramp / 2

    def piece(duration, coefficients):
        zeros = SimpleNamespace(p=_array([0.0] * 8))
        moving = SimpleNamespace(p=_array(coefficients + [0.0] * (8 - len(coefficients))))
        polys = {f"p{a}": (moving if a == axis else zeros) for a in AXES}
        return SimpleNamespace(duration=duration, pyaw=zeros, **polys)

    up = [0, 0, 0, 0, 2.5 * speed / ramp**3, -3 * speed / ramp**4, speed / ramp**5]
    # braking: distance = V t - (speed-up curve)
    down = [half + speed * cruise, speed, 0, 0] + [-c for c in up[4:]]
    pieces = [piece(ramp, up), piece(cruise, [half, speed]), piece(ramp, down)]
    return SimpleNamespace(polynomials=pieces, duration=2 * ramp + cruise)


def _array(values):
    import numpy as np
    return np.array(values, dtype=float)


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--axis", required=True, choices=list(AXES))
    parser.add_argument("--length", type=float, help="pass length in m")
    parser.add_argument("--speeds", type=float, nargs="+", help="speeds in m/s")
    args = parser.parse_args(argv)
    length = args.length or LENGTH[args.axis]
    speeds = args.speeds or SPEEDS[args.axis]
    passes = [make_pass(args.axis, length, v) for v in speeds]
    index = AXES.index(args.axis)
    box = [0.5, 0.5, 0.5]
    box[index] += length / 2
    height = 0.6 + length / 2 if args.axis == "z" else 1.0

    def shift(distance):
        goal = [0.0, 0.0, 0.0]
        goal[index] = distance
        return goal

    def manoeuvre(f):
        f.label("hover")
        f.watch(3.0)
        f.label("move")
        f.cf.goTo(shift(-length / 2), 0.0, 3.0, relative=True)
        f.watch(4.0)
        for number, (speed, trajectory) in enumerate(zip(speeds, passes), start=1):
            for repeat in range(1, REPEATS + 1):
                for name, back in (("fwd", False), ("back", True)):
                    f.label(f"{name}_{speed}_{repeat}")
                    f.cf.startTrajectory(number, timescale=1.0, reverse=back, relative=True)
                    f.watch(trajectory.duration + PAUSE_S)
        f.label("move")
        f.cf.goTo(shift(length / 2), 0.0, 3.0, relative=True)
        f.watch(3.5)

    base = sl.run_base("E7", args.config, f"axis{args.axis}")
    link = sl.Link()
    rec = sl.Recorder(link, list(sl.TOPICS))
    for number, trajectory in enumerate(passes, start=1):
        link.cf.uploadTrajectory(number, 3 * (number - 1), trajectory)
    status = fl.fly(link, rec, manoeuvre, height, box)
    rec.save(base)
    sl.save_info(base, "E7", args.config, status, axis=args.axis, length_m=length, speeds_m_s=speeds)


if __name__ == "__main__":
    sl.run_main(main)
