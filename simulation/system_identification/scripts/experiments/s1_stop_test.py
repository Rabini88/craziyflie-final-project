"""S1. Stop test, WITHOUT PROPELLERS. Do this every day before E4 and E5 (protocol 3.1).

Run:    python3 s1_stop_test.py            (server with crazyflies_bench.yaml)
Test 1: the script stops the motors.
Test 2: YOU press Ctrl+C while the motors turn. They must stop.
Test 3: the motors turn until you pull the battery cord.
"""
import argparse

import sysid_link as sl

PWM = 10000


def main(argv=None):
    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    sl.console.confirm("Take all four PROPELLERS OFF. Clamp the drone. The motors will turn.",
                       "PROPS-OFF")
    link = sl.Link()
    rec = sl.Recorder(link, ["motors"])

    with sl.MotorOverride(link, rec) as motors:
        motors.command(PWM)
        motors.hold(3)
        sample = rec.latest("motors")
        print("Speeds:", [round(sample[f"n{i}_rpm"]) for i in range(1, 5)], "RPM")
    if motors.running:
        raise sl.SafetyStop("Test 1 FAILED.")
    print("Test 1 OK: the script stopped the motors.")

    sl.console.wait_enter("Test 2: press Enter, then press Ctrl+C while the motors turn.", key="test2")
    rec.flush()
    try:
        with sl.MotorOverride(link, rec) as motors:
            motors.command(PWM)
            motors.hold(20)
        print("Test 2 NOT DONE: no Ctrl+C in 20 s.")
    except KeyboardInterrupt:
        print("Test 2 " + ("FAILED." if motors.running else "OK: Ctrl+C stopped the motors."))

    sl.console.wait_enter("Test 3: press Enter, wait for the motors, then PULL THE BATTERY CORD.",
                          key="test3")
    rec.flush()
    try:
        with sl.MotorOverride(link, rec) as motors:
            motors.command(PWM)
            motors.hold(20)
        print("Test 3 NOT DONE: the cord was not pulled in 20 s.")
    except sl.SafetyStop as exc:
        print(f"Test 3: the drone is gone ({exc}) If you pulled the cord and the motors stopped, "
              "the test passed. The 'STOP NOT CONFIRMED' warning is expected here.")


if __name__ == "__main__":
    sl.run_main(main)
