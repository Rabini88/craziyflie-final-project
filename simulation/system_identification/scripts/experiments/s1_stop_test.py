"""S1. Stop test at the lowest speed (PWM 7000). Do this every day before E4 and E5 (protocol 3.1).

Run:    python3 s1_stop_test.py            (server with crazyflies_bench.yaml)
        or button 5 in VS Code, which also starts the server.
Test 1: the script stops the motors.
Test 2: YOU press Ctrl+C while the motors turn. They must stop.
Test 3: the script goes silent. The drone must stop the motors by itself (heartbeat).
Test 4: YOU unplug the Crazyradio while the motors turn. The drone must stop them by itself.

The firmware with the automatic stop (motorGuard) is needed. The propellers may stay on:
PWM 7000 is Bitcraze's idle speed, far below hover (about 35000).
"""
import argparse

import sysid_link as sl

PWM = 7000


def spin_down(link, rec):
    """Print how long the motors needed to stand still, from the drone's clock."""
    link.sleep(1.5)
    rows = rec.rows["motors"]
    last_on = max((i for i, r in enumerate(rows) if any(r[2:6])), default=None)
    if last_on is None:
        return
    still = next((r[0] for r in rows[last_on + 1:] if not any(r[6:10])), None)
    print("  All four motors stood still "
          + (f"{(still - rows[last_on][0]) / 1000:.2f} s after the command went to 0." if still is not None
             else "later than 1.5 s, or the drone did not report it. LOOK at the motors."))


def main(argv=None):
    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    sl.console.confirm("PROPELLERS WILL TURN slowly. M4 checked by hand and nothing found, USB cable off, "
                       "glasses on, everyone clear of the drone.", "SPIN")
    link = sl.Link()
    rec = sl.Recorder(link, ["motors"])

    print("Test 1: 3 s, then the script stops the motors.")
    with sl.MotorOverride(link, rec) as motors:
        motors.command(PWM)
        motors.hold(3)
        sample = rec.latest("motors")
        print("Speeds:", [round(sample[f"n{i}_rpm"]) for i in range(1, 5)], "RPM")
    if motors.running:
        raise sl.SafetyStop("Test 1 FAILED.")
    print("Test 1 OK: the script stopped the motors.")
    spin_down(link, rec)

    sl.console.wait_enter("Test 2: press Enter, then press Ctrl+C while the motors turn.", key="test2")
    rec.flush()
    try:
        with sl.MotorOverride(link, rec) as motors:
            motors.command(PWM)
            motors.hold(20)
        raise sl.SafetyStop("Test 2 NOT DONE: no Ctrl+C in 20 s.")
    except KeyboardInterrupt:
        if motors.running:
            raise sl.SafetyStop("Test 2 FAILED.")
        print("Test 2 OK: Ctrl+C stopped the motors.")
    spin_down(link, rec)

    sl.console.wait_enter("Test 3: press Enter. The script goes silent after 2 s and the drone must stop "
                          "the motors by itself.", key="test3")
    rec.flush()
    with sl.MotorOverride(link, rec) as motors:
        motors.command(PWM)
        motors.hold(2)
        silent = link.time()
        while link.time() - silent < 3 and any(rec.latest("motors")[f"pwm{i}"] for i in range(1, 5)):
            link.sleep(0.01)        # no heartbeat here
        waited = link.time() - silent
    if waited >= 3:
        raise sl.SafetyStop("Test 3 FAILED: the drone did not stop the motors by itself.")
    print(f"Test 3 OK: the drone cut the command {waited:.2f} s after the script went silent.")
    spin_down(link, rec)

    sl.console.wait_enter("Test 4: press Enter, wait for the motors, then UNPLUG THE CRAZYRADIO from the "
                          "computer. Watch the motors: they must stop within about a second.", key="test4")
    rec.flush()
    try:
        with sl.MotorOverride(link, rec) as motors:
            motors.command(PWM)
            motors.hold(20)
        raise SystemExit("Test 4 NOT DONE: the radio was not unplugged in 20 s.")
    except sl.SafetyStop as exc:
        print(f"Test 4: {exc} It passed only if YOU SAW the motors stop. The 'STOP NOT CONFIRMED' "
              "warning is expected here.")


if __name__ == "__main__":
    sl.run_main(main)
