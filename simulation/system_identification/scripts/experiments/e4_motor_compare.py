"""Motor comparison before E4: do all four motors reach the same speed? PROPELLERS ON.

Run:    python3 e4_motor_compare.py --config CFB-A     (server with crazyflies_bench.yaml)
        or button 6 in VS Code, which also starts the server.
        Pass s1_stop_test.py first, on the same day.
One run of about 15 s: 2 s to start slowly, then 2 s at each level, from the slow test up to PWM 30000 (below hover,
about 35000). No scale reading is needed.
Output: a table, *_motors.csv and *_imu.csv (100 Hz), .json
"""
import argparse

import sysid_link as sl
from s1_stop_test import spin_down

LEVELS = [7000, 10000, 15000, 20000, 25000, 30000]
SETTLE_S, WINDOW_S = 0.8, 1.2
START_PWM, START_S = 7000, 2     # on 2026-12-30 M2 did not start when E4 began at 15000
E4_LOWEST = 15000       # the lowest level of E4
OK_PERCENT = 3          # protocol, section E4
HOLD_PERCENT = 10       # our own limit
STOP_PERCENT = 25       # end the run at once


def deviations(speeds):
    """Each motor against the mean of the other three [%]."""
    total = sum(speeds)
    return [100 * (n / ((total - n) / 3) - 1) for n in speeds]


def slow_start(motors, rec, max_gap=None):
    """Start at a low speed, and go on only when all four motors turn steadily.
    max_gap: largest allowed gap of a motor to the other three [%]. Returns the mean speeds [RPM]."""
    rec.label = "start"
    first = len(rec.rows["motors"])
    motors.command(START_PWM)
    motors.hold(START_S)
    rows = [r for r in rec.rows["motors"][first:] if r[2] > 0]      # r: t_ms, label, 4 x pwm, 4 x rpm, battery
    times = []
    for i in range(4):
        up = [r[0] - rows[0][0] for r in rows if 1000 <= r[6 + i] != sl.RPM_INVALID]
        times.append(f"M{i + 1} {up[0]:.0f} ms" if up else f"M{i + 1} never")
    print("  Slow start, time to 1000 RPM: " + ", ".join(times))
    speeds = [min(r[6 + i] for r in rows[-30:]) for i in range(4)]
    if min(speeds) < 1000:
        raise sl.SafetyStop(f"A motor did not start at PWM {START_PWM}. Lowest speeds: {speeds} RPM.")
    speeds = [round(sum(r[6 + i] for r in rows[-30:]) / 30) for i in range(4)]
    if max_gap and max(abs(d) for d in deviations(speeds)) > max_gap:
        raise sl.SafetyStop(f"A motor is more than {max_gap} % off the others at the slow start: {speeds} RPM.")
    return speeds


def verdict(table):
    """table: {pwm: four deviations}. Judge only the levels that E4 uses."""
    used = [pwm for pwm in table if pwm >= E4_LOWEST]
    worst_motor = max(range(4), key=lambda i: max(abs(table[p][i]) for p in used))
    values = [abs(table[p][worst_motor]) for p in used]
    text = f"Largest gap in the E4 range: M{worst_motor + 1}, {max(values):.1f} %."
    if max(values) <= OK_PERCENT:
        return f"GO: {text} The E4 sweeps up, down, up can start."
    if max(values) <= HOLD_PERCENT and values[-1] < values[0]:
        return (f"GO, BUT NOT 'max': {text} It shrinks with speed. The sweeps up, down, up can start, "
                "and that motor needs its own speed line.")
    return f"HOLD: {text} Do not start E4 yet."


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    args = parser.parse_args(argv)
    sl.console.confirm("PROPELLERS WILL SPIN for 15 s, up to PWM 30000 (much faster and louder than the slow "
                       "test). Rig held down, USB cable off, glasses on, everyone clear, one person at Ctrl+C, "
                       "s1_stop_test.py passed today.", "SPIN")
    link = sl.Link()
    rec = sl.Recorder(link, ["motors", "imu"])
    base = sl.run_base("MotorCompare", args.config, "run")
    status, table = "stopped", {}
    try:
        with sl.MotorOverride(link, rec) as motors:
            slow_start(motors, rec)
            for pwm in LEVELS:
                rec.label = "settle"
                motors.command(pwm)
                motors.hold(SETTLE_S)
                rec.label = f"P{pwm}"
                motors.hold(WINDOW_S)
                rec.label = "settle"
                samples = [s for s in rec.select("motors", f"P{pwm}") if s["pwm1"] == pwm]
                speeds = [sl.mean_valid(samples, f"n{i}_rpm") for i in range(1, 5)]
                table[pwm] = deviations(speeds)
                print(f"PWM {pwm:5d}: " + "  ".join(
                    f"M{i + 1} {n:6.0f} ({d:+5.1f} %)" for i, (n, d) in enumerate(zip(speeds, table[pwm])))
                    + f"  battery {sl.mean_valid(samples, 'vbat_mV') / 1000:.2f} V")
                if not max(abs(d) for d in table[pwm]) < STOP_PERCENT:
                    raise sl.SafetyStop(f"A motor is more than {STOP_PERCENT} % off the others.")
        status = "ok"
        rec.label = "end"
        spin_down(link, rec)
        print("(In brackets: each motor against the mean of the other three.)\n" + verdict(table))
    finally:
        rec.save(base)
        sl.save_info(base, "MotorCompare", args.config, status, levels=LEVELS,
                     deviation_percent={str(k): v for k, v in table.items()})


if __name__ == "__main__":
    sl.run_main(main)
