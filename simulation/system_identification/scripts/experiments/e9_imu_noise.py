"""E9. IMU noise at rest, motors off. For the estimation team.

Also used for E11 (mocap noise and latency) with crazyflies_arena_still.yaml:
        python3 e9_imu_noise.py --config CFB-A --name E11 --minutes 6

Run:    python3 e9_imu_noise.py --config CFB-A --minutes 30
        Server: crazyflies_bench.yaml
Output: *_imu.csv at 100 Hz (gyro in deg/s, accelerometer in g), .json
Limits: 100 Hz is the most this radio logging gives. The values are the ones the
        firmware's estimator uses, after the firmware's own filtering.
"""
import argparse

import sysid_link as sl


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--minutes", type=float, default=30)  # 30 min shows the bias drift (estimation)
    parser.add_argument("--name", default="E9", choices=["E9", "E11"])  # E11: other file names
    args = parser.parse_args(argv)
    base = sl.run_base(args.name, args.config, "rest")
    link = sl.Link()
    rec = sl.Recorder(link, ["motors", "imu", "locpos", "locquat"])  # locpos/locquat: only with crazyflies_arena_still.yaml (E11)
    sl.ensure_motors_off(link, rec)
    sl.console.wait_enter("Drone flat on a table, nobody touches the table. Press Enter.", key="rest")
    rec.flush()
    rec.label = "rest"
    try:
        link.sleep(args.minutes * 60)
    except KeyboardInterrupt:
        print("Stopped early. The data so far is kept.")
    rec.label = ""
    rec.save(base)
    sl.save_info(base, args.name, args.config, minutes=args.minutes)


if __name__ == "__main__":
    sl.run_main(main)
