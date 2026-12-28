"""E10. Flow deck sensors, motors off: the drone is held by hand. For the estimation team.

Run:    python3 e10_flow_deck.py --config CFB-A --part A     lab day, no mocap
        Server: crazyflies_flow.yaml
        python3 e10_flow_deck.py --config CFB-A --part B     flight day, with mocap
        Server: crazyflies_arena.yaml, and in a third terminal `ros2 bag record /poses`
Output: *_flow.csv (deltaX, deltaY, squal, outlierCount, zrange), *_imu.csv, *_motors.csv
        at 100 Hz, .json with the heights. Each part of the run is a label in the CSV files.
The motors stay off: the script checks it, and nothing here commands them.
Part A: still at 0.3, 0.6, 1.0, 1.5, 2.0 m (30 s each), then 3 passes from the textured
        floor onto the plain floor at 0.5 m, then one slow descent from 0.3 m to the floor.
Part B: still at 0.5 and 1.0 m (30 s each), then 5 slow passes along x and 5 along y at
        0.5 m and at 1.0 m (8 s each), with mocap as the truth.
Each step starts when Enter is pressed, and then runs for a fixed time.
"""
import argparse

import sysid_link as sl

STILL_S, PASS_S, PLAIN_S, DESCENT_S = 30.0, 8.0, 8.0, 10.0
HEIGHTS = {"A": (0.30, 0.60, 1.00, 1.50, 2.00), "B": (0.50, 1.00)}
PASSES, PLAIN_PASSES = 5, 3


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--part", required=True, choices=["A", "B"])
    args = parser.parse_args(argv)
    base = sl.run_base("E10", args.config, args.part)
    link = sl.Link()
    rec = sl.Recorder(link, ["motors", "imu", "flow"])
    link.sleep(0.5)
    if not rec.rows["flow"]:
        raise sl.SafetyStop("No Flow deck data. Start the server with crazyflies_flow.yaml "
                            "(part A) or crazyflies_arena.yaml (part B).")
    sl.ensure_motors_off(link, rec)

    def step(label, seconds, text):
        rec.label = ""
        sl.console.wait_enter(f"{text} Press Enter to start ({seconds:.0f} s).", key=label)
        rec.flush()
        rec.label = label
        link.sleep(seconds)
        rec.label = ""

    try:
        for h in HEIGHTS[args.part]:
            step(f"h{h:.2f}", STILL_S, f"Hold the drone level and still, sensor {h:.2f} m above "
                                       "the textured floor (tape measure).")
        if args.part == "A":
            for n in range(1, PLAIN_PASSES + 1):
                step(f"plain{n}", PLAIN_S, "At 0.5 m, move the drone slowly from the textured "
                                           "floor onto the plain floor and back.")
            step("descent", DESCENT_S, "Lower the drone slowly from 0.3 m to the floor.")
        else:
            for h in HEIGHTS["B"]:
                for axis in "xy":
                    for n in range(1, PASSES + 1):
                        step(f"{axis}{h:.2f}_{n}", PASS_S, f"At {h:.2f} m, move the drone slowly "
                                                           f"and steadily along {axis}, level.")
    except KeyboardInterrupt:
        print("Stopped early. The data so far is kept.")
    rec.save(base)
    sl.save_info(base, "E10", args.config, part=args.part,
                 heights_m=list(HEIGHTS[args.part]), still_s=STILL_S, pass_s=PASS_S)


if __name__ == "__main__":
    sl.run_main(main)
