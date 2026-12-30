"""E4. Thrust and motor speed map, on the scale rig. PROPELLERS ON.

Run:    python3 e4_thrust_map.py --config CFB-A --sweep up     (then down, then up)
        python3 e4_thrust_map.py --config CFB-A --sweep max    (maximum thrust)
        Server: crazyflies_bench.yaml. Pass s1_stop_test.py first, on the same day.
Input:  the scale readings in grams, typed by you while the motors rest.
Output: *_levels.csv (one row per level), *_motors.csv (100 Hz log), .json

With --auto you type only SPIN: the computer speaks before every motor start and at every
reading window, somebody films the scale with sound, and e4_add_readings.py adds the
readings afterwards. The run ends by itself when a motor falls behind or the rig tips.

--demo is the same spoken run to show to people. It writes no files. No scale is needed.

Film the scale display. At each level the computer beeps when the reading
window opens and again when it closes. Read the mean value in that window.
"""
import argparse
import math
import subprocess
import time

import sysid_link as sl
from e4_motor_compare import START_S, deviations, slow_start

LEVELS = list(range(15000, 55001, 5000))
SETTLE_S, WINDOW_S, REST_S = 2, 5, 20
HIGH_PWM = 45000     # from here every level gets its own rest (10 s limit, section 3.1)
GAP_STOP_PERCENT = 15        # stop when a motor is this far off the other three (M4 was 10 % low)
UPSIDE_DOWN_G = -0.9          # acc z on the rig is about -1 g, a larger value means it tips
MAX_THRUST_G = 150           # a larger scale change is a typing error
DROP_STOP_PERCENT = 7        # stop when a motor loses this much of its own speed within a level
# --m4-slow (decision of 2026-12-30): M4 lost about 350 RPM after the first two sweeps, so it was
# 27 % slow at the slow start and 15 % at 15000. This lets that through, but nothing clearly worse.
M4_START_PERCENT = 33


def gap_limits(pwm, m4_slow):
    """Largest allowed gap of M1..M4 to the other three [%]."""
    m4 = 18 if pwm < 20000 else 15 if pwm < 30000 else 12
    return [GAP_STOP_PERCENT] * 3 + [m4 if m4_slow else GAP_STOP_PERCENT]


HEADER = (["sweep", "level", "pwm_cmd", "R0_g", "R_g"] + sl.TOPICS["motors"]
          + ["temp_C", "pressure_hPa"])


class AutoConsole(sl.Console):
    """Asks for SPIN and then speaks instead of asking. All readings stay empty (NaN) until e4_add_readings.py."""

    def __init__(self):
        self.starts, self.link = 0, None

    def say(self, text, wait=False):
        print(f"  [spoken] {text}", flush=True)
        try:
            process = subprocess.Popen(["spd-say", "-w", "-r", "-10", text], stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL)
        except OSError:
            return
        end = time.time() + 20
        while wait and process.poll() is None and time.time() < end:
            self.link.sleep(0.05)       # keep receiving the drone's data

    def ask_float(self, text, key):
        return math.nan

    def wait_enter(self, text, key):
        print(text)
        self.starts += 1
        if self.starts == 1:
            self.say("E 4 test. The motors will start in 10 seconds. Stay clear. "
                     "To stop, pull out the Crazyradio.", wait=True)
            self.link.sleep(10)
        self.say("Motors starting. 3. 2. 1.", wait=True)


def watched_hold(motors, rec, seconds, blind, limits):
    """hold(), and end the run when a motor falls behind or the drone tips. blind: spin-up time."""
    first = None
    while seconds > 1e-6:
        part = min(0.25, seconds)
        motors.hold(part)
        seconds, blind = seconds - part, blind - part
        if blind > 0:
            continue
        rows = rec.rows["motors"][-15:]
        valid = [[r[6 + i] for r in rows if r[6 + i] != sl.RPM_INVALID] for i in range(4)]
        speeds = [sum(v) / len(v) if v else 0 for v in valid]
        if min(speeds) < 500:
            raise sl.SafetyStop(f"A motor is not turning properly: {[round(n) for n in speeds]} RPM.")
        gaps = deviations(speeds)
        first = first or speeds
        if any(n < (1 - DROP_STOP_PERCENT / 100) * f for n, f in zip(speeds, first)):
            raise sl.SafetyStop(f"A motor lost speed at a constant command: {[round(n) for n in first]} -> "
                                f"{[round(n) for n in speeds]} RPM.")
        if any(abs(d) > limit for d, limit in zip(gaps, limits)):
            raise sl.SafetyStop("A motor is too far off the others: "
                                + ", ".join(f"M{i + 1} {d:+.0f} %" for i, d in enumerate(gaps)))
        z = sum(r[7] for r in rec.rows["imu"][-25:]) / len(rec.rows["imu"][-25:])
        if z > UPSIDE_DOWN_G:
            raise sl.SafetyStop(f"The drone is not upside down and level any more (acc z {z:+.2f} g).")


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


def ask_reading(text, key, r0):
    """Ask for a scale reading, and again if it cannot be right. Thrust makes the scale read more."""
    while True:
        value = sl.console.ask_float(text, key=key)
        if math.isnan(value) or r0 <= value <= r0 + MAX_THRUST_G:
            return value
        print(f"  That is {value - r0:+.1f} g against the rest reading. Expected 0 to +{MAX_THRUST_G} g. Type it "
              "again. If the scale really showed this, press Ctrl+C and do not go on.")


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--sweep", required=True, choices=["up", "down", "max"])
    parser.add_argument("--auto", action="store_true", help="spoken, without typing the readings, see above")
    parser.add_argument("--demo", action="store_true", help="like --auto, but it writes no files")
    parser.add_argument("--m4-slow", action="store_true", help="allow the slower M4 of 2026-12-30, see gap_limits()")
    args = parser.parse_args(argv)
    args.auto = args.auto or args.demo
    if args.auto:
        sl.console = AutoConsole()
        print("DEMO: nothing will be saved." if args.demo else "REAL E4 RUN: the data will be saved.")
    if args.sweep == "max":
        groups, settle, window, rest = [[65535]] * 3, 1, 1, 60
    else:
        levels = LEVELS if args.sweep == "up" else LEVELS[::-1]
        groups, settle, window, rest = make_groups(levels), SETTLE_S, WINDOW_S, REST_S

    ask = sl.console.ask_float
    sl.console.confirm("PROPELLERS WILL SPIN. Glasses on, rig fixed, one person at Ctrl+C, "
                       "s1_stop_test.py passed today.", "SPIN")
    temp = ask("Room temperature [deg C]: ", key="temp")
    pressure = ask("Air pressure [hPa]: ", key="pressure")
    r0 = ask("Rest reading R0 [g]: ", key="R0")

    base = None if args.demo else sl.run_base("E4", args.config, args.sweep)
    link = sl.Link()
    sl.console.link = link
    rec = sl.Recorder(link, ["motors", "imu"])  # imu: vibration noise for estimation
    start_rpm = []          # mean speeds at PWM 7000, before every group
    results, level, status, r0_end, motors = [], 0, "stopped", None, None
    try:
        for index, group in enumerate(groups):
            done = []
            sl.console.wait_enter(f"\nNEXT: PWM {', '.join(map(str, group))}, {START_S + len(group) * (settle + window)} s. "
                                  "MOTORS START when you press Enter. Everyone clear, camera on the scale? ",
                                  key="next")
            rec.flush()
            with sl.MotorOverride(link, rec) as motors:
                start_rpm.append(slow_start(motors, rec, M4_START_PERCENT if args.m4_slow else None))
                for pwm in group:
                    level += 1
                    limits = gap_limits(pwm, args.m4_slow)
                    rec.label = "settle"
                    motors.command(pwm)
                    watched_hold(motors, rec, settle, 1.0, limits)
                    print(f"\a  Level {level}, PWM {pwm}: READ THE SCALE NOW")
                    if args.auto:
                        sl.console.say(f"Level {level}. Read.")
                    rec.label = f"L{level}"
                    watched_hold(motors, rec, window, 0, limits)
                    rec.label = "settle"
                    print("\a  window closed")
                    if args.auto:
                        sl.console.say("End.")
                    samples = rec.select("motors", f"L{level}")
                    speeds = [sl.mean_valid(samples, f"n{i}_rpm") for i in range(1, 5)]
                    gaps = deviations(speeds)
                    print("  " + "  ".join(f"M{i + 1} {n:.0f} RPM ({d:+.1f} %)"
                                           for i, (n, d) in enumerate(zip(speeds, gaps)))
                          + f"  battery {sl.mean_valid(samples, 'vbat_mV') / 1000:.2f} V")
                    if not all(abs(d) < limit for d, limit in zip(gaps, limits)):
                        raise sl.SafetyStop(f"A motor is too far off the other three (limits {limits} %).")
                    done.append((level, pwm))
            rec.label = "rest"
            for number, pwm in done:
                samples = rec.select("motors", f"L{number}")
                reading = ask_reading(f"  Scale reading for level {number} (PWM {pwm}) [g]: ", f"L{number}", r0)
                means = [round(sl.mean_valid(samples, c), 1) for c in sl.TOPICS["motors"]]
                results.append([args.sweep, number, pwm, r0, reading, *means, temp, pressure])
            if index < len(groups) - 1:
                print(f"  Resting the motors for {rest} s ...")
                link.sleep(rest)
        r0_end = ask("Rest reading at the end [g]: ", key="R0")
        status = "needs readings" if args.auto else "ok"
        if abs(r0_end - r0) > 0.05:
            print(f"R0 changed by {r0_end - r0:+.2f} g (limit 0.05): REPEAT THIS SERIES.")
            status = "R0 drift"
    finally:
        # keep what was measured, also after a stop
        if base:
            sl.write_csv(f"{base}_levels.csv", HEADER, results)
            rec.save(base)
            sl.save_info(base, "E4", args.config, status, sweep=args.sweep, R0_start_g=r0,
                         R0_end_g=r0_end, temp_C=temp, pressure_hPa=pressure, start_rpm=start_rpm,
                         **({"note": "M4 slower than in the first two sweeps, run on purpose (--m4-slow). "
                                     "At the slow start: 1960 RPM at 21:12, 2280 RPM before. "
                                     "Looked at by hand at 21:17: nothing found, motor cold."}
                            if args.m4_slow else {}))
        if args.auto and motors:
            sl.console.say("Warning. The motors may still be on. Pull out the Crazyradio." if motors.running else
                           "Test stopped early. The motors are off." if status == "stopped" else
                           "Test finished. The motors are off.", wait=True)


if __name__ == "__main__":
    sl.run_main(main)
