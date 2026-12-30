"""E5. Motor time constant: steps between two PWM values, on the E4 rig. PROPELLERS ON.

Run:    python3 e5_motor_step.py --config CFB-A --series 1     (then 2, new battery)
        Server: crazyflies_bench.yaml. Pass s1_stop_test.py first, on the same day.
Output: *_motors.csv at 100 Hz, .json
Limits: about 5 samples per time constant. The analysis finds each step in the logged PWM.
"""
import argparse

import sysid_link as sl

LOW, HIGH = 30000, 42000    # hover is about 35000, between the two
STEP_S, CYCLES = 0.6, 20


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--series", required=True, type=int)
    args = parser.parse_args(argv)
    sl.console.confirm("PROPELLERS WILL SPIN for about 26 s. Glasses on, rig fixed, one person "
                       "at Ctrl+C, s1_stop_test.py passed today.", "SPIN")
    base = sl.run_base("E5", args.config, f"series{args.series}")
    link = sl.Link()
    rec = sl.Recorder(link, ["motors", "imu"])  # imu: vibration noise for estimation
    status = "stopped"
    try:
        with sl.MotorOverride(link, rec) as motors:
            rec.label = "settle"
            motors.command(LOW)
            motors.hold(2)
            for cycle in range(1, CYCLES + 1):
                rec.label = f"C{cycle}"
                motors.command(HIGH)
                motors.hold(STEP_S)
                motors.command(LOW)
                motors.hold(STEP_S)
            rec.label = "end"
        status = "ok"
    finally:
        rec.save(base)
        sl.save_info(base, "E5", args.config, status, series=args.series,
                     low=LOW, high=HIGH, step_s=STEP_S, cycles=CYCLES)
    pwm = [row[2] for row in rec.rows["motors"] if row[2] in (LOW, HIGH)]
    steps = sum(a != b for a, b in zip(pwm, pwm[1:]))
    print(f"Steps found in the logged PWM: {steps} (expected {2 * CYCLES - 1} to {2 * CYCLES})")


if __name__ == "__main__":
    sl.run_main(main)
