"""Add the scale readings to the newest E4 run made with --auto. No drone needed.

Run: python3 e4_add_readings.py --config CFB-A        (it asks for every number)
     python3 e4_add_readings.py --config CFB-A --r0 300.12 --r0-end 300.14 --temp 22 --pressure 1010
         --readings 310.2 318.4 ...      (one per level, in the order they were spoken)
"""
import argparse
import csv
import json

import sysid_link as sl
from e4_thrust_map import MAX_THRUST_G


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    for name in ("--r0", "--temp", "--pressure"):
        parser.add_argument(name, type=float)
    parser.add_argument("--r0-end", type=float, help="without it the readings are saved, but the run still waits")
    parser.add_argument("--readings", type=float, nargs="+")
    args = parser.parse_args(argv)
    waiting = [p for p in sorted(sl.DATA_DIR.glob(f"E4_{args.config}_*.json"))
               if json.loads(p.read_text(encoding="utf-8"))["status"] == "needs readings"]
    if not waiting:
        raise SystemExit("No E4 run is waiting for readings.")
    info_path = waiting[-1]
    levels_path = info_path.with_name(info_path.stem + "_levels.csv")
    with open(levels_path, newline="", encoding="utf-8") as f:
        header, *rows = list(csv.reader(f))
    if args.readings is None:
        print(f"Run {info_path.stem}: sweep {rows[0][0]}, {len(rows)} levels, in the order they were spoken.")
        ask = lambda text: sl.console.ask_float(text, key="")
        args.r0 = ask("Scale before the first run, motors off [g]: ")
        args.readings = [ask(f"Level {row[1]} (PWM {row[2]}) [g]: ") for row in rows]
        args.r0_end = ask("Scale after the last run, motors off [g]: ")
        args.temp, args.pressure = ask("Room temperature [deg C]: "), ask("Air pressure [hPa]: ")
    if None in (args.r0, args.temp, args.pressure):
        raise SystemExit("Give --r0, --temp and --pressure too.")
    if len(rows) != len(args.readings):
        raise SystemExit(f"{len(rows)} levels were run, but {len(args.readings)} readings were given.")
    for row, reading in zip(rows, args.readings):
        if not args.r0 <= reading <= args.r0 + MAX_THRUST_G:
            raise SystemExit(f"{reading} g at PWM {row[2]} cannot be right (rest {args.r0} g).")
        for name, value in (("R0_g", args.r0), ("R_g", reading), ("temp_C", args.temp),
                            ("pressure_hPa", args.pressure)):
            row[header.index(name)] = value
    by_pwm = [row[header.index("R_g")] for row in sorted(rows, key=lambda r: float(r[2]))]
    if by_pwm != sorted(by_pwm):
        raise SystemExit("The readings do not rise with the PWM. Check their order.")
    drift = None if args.r0_end is None else args.r0_end - args.r0
    status = "needs readings" if drift is None else "ok" if abs(drift) <= 0.05 else "R0 drift"
    info = json.loads(info_path.read_text(encoding="utf-8"))
    info.update(status=status, R0_start_g=args.r0, R0_end_g=args.r0_end,
                temp_C=args.temp, pressure_hPa=args.pressure)
    sl.write_csv(levels_path, header, rows)
    info_path.write_text(json.dumps(info, indent=2), encoding="utf-8")
    print(f"{info_path.stem}: {len(rows)} readings added, "
          + ("the reading at the end is missing" if drift is None else f"R0 changed by {drift:+.2f} g")
          + f", status: {status}")


if __name__ == "__main__":
    main()
