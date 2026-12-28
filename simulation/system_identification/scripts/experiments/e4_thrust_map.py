"""E4. Thrust and motor speed map, on the scale rig. PROPELLERS ON.

Run:    python3 e4_thrust_map.py --config CFB-A --sweep up     (then down, then up)
        python3 e4_thrust_map.py --config CFB-A --sweep max    (maximum thrust)
        Server: crazyflies_bench.yaml. Pass s1_stop_test.py first, on the same day.
Input:  the scale readings in grams, typed by you while the motors rest.
Output: *_levels.csv (one row per level), *_motors.csv (100 Hz log), .json

Film the scale display. At each level the computer beeps when the reading
window opens and again when it closes. Read the mean value in that window.
"""
import argparse

import sysid_link as sl

LEVELS = list(range(15000, 55001, 5000))
SETTLE_S, WINDOW_S, REST_S = 2, 5, 20
HIGH_PWM = 45000     # from here every level gets its own rest (10 s limit, section 3.1)
HEADER = (["sweep", "level", "pwm_cmd", "R0_g", "R_g"] + sl.TOPICS["motors"]
          + ["temp_C", "pressure_hPa"])


def make_groups(levels):
    """Split the levels into runs without rest. Below HIGH_PWM up to 3 levels
    together, as in the protocol. These runs are longer than 10 s, but at low thrust."""
    groups = []
    for pwm in levels:
        if groups and len(groups[-1]) < 3 and pwm < HIGH_PWM and max(groups[-1]) < HIGH_PWM:
            groups[-1].append(pwm)
        else:
            groups.append([pwm])
    return groups


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--sweep", required=True, choices=["up", "down", "max"])
    args = parser.parse_args(argv)
    if args.sweep == "max":
        groups, settle, window, rest = [[65535]] * 3, 1, 1, 60
    else:
        levels = LEVELS if args.sweep == "up" else LEVELS[::-1]
        groups, settle, window, rest = make_groups(levels), SETTLE_S, WINDOW_S, REST_S

    ask = sl.console.ask_float
    sl.console.confirm("PROPELLERS WILL SPIN. Glasses on, rig fixed, pull cord in hand, "
                       "s1_stop_test.py passed today.", "SPIN")
    temp = ask("Room temperature [deg C]: ", key="temp")
    pressure = ask("Air pressure [hPa]: ", key="pressure")
    r0 = ask("Rest reading R0 [g]: ", key="R0")

    base = sl.run_base("E4", args.config, args.sweep)
    link = sl.Link()
    rec = sl.Recorder(link, ["motors", "imu"])  # imu: vibration noise for estimation
    results, level, status, r0_end = [], 0, "stopped", None
    try:
        for index, group in enumerate(groups):
            done = []
            rec.flush()
            with sl.MotorOverride(link, rec) as motors:
                for pwm in group:
                    level += 1
                    rec.label = "settle"
                    motors.command(pwm)
                    motors.hold(settle)
                    print(f"\a  Level {level}, PWM {pwm}: READ THE SCALE NOW")
                    rec.label = f"L{level}"
                    motors.hold(window)
                    rec.label = "settle"
                    print("\a  window closed")
                    done.append((level, pwm))
            rec.label = "rest"
            for number, pwm in done:
                samples = rec.select("motors", f"L{number}")
                reading = ask(f"  Scale reading for level {number} (PWM {pwm}) [g]: ", key=f"L{number}")
                means = [round(sl.mean_valid(samples, c), 1) for c in sl.TOPICS["motors"]]
                results.append([args.sweep, number, pwm, r0, reading, *means, temp, pressure])
            if index < len(groups) - 1:
                print(f"  Resting the motors for {rest} s ...")
                link.sleep(rest)
        r0_end = ask("Rest reading at the end [g]: ", key="R0")
        status = "ok"
        if abs(r0_end - r0) > 0.05:
            print(f"R0 changed by {r0_end - r0:+.2f} g (limit 0.05): REPEAT THIS SERIES.")
            status = "R0 drift"
    finally:
        # keep what was measured, also after a stop
        sl.write_csv(f"{base}_levels.csv", HEADER, results)
        rec.save(base)
        sl.save_info(base, "E4", args.config, status, sweep=args.sweep, R0_start_g=r0,
                     R0_end_g=r0_end, temp_C=temp, pressure_hPa=pressure)


if __name__ == "__main__":
    sl.run_main(main)
