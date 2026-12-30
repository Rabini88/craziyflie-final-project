"""Read from the drone how its automatic stop ended the last run. No motor turns.

  guard_report.py              print the report
  guard_report.py --dry-test   test the automatic stop with motor command 0 (nothing turns)
"""
import sys
import time

import cflib.crtp
from cflib.crazyflie.log import LogConfig

import slow_spin as s

REASONS = {0: "by command", 1: "by the drone itself: nothing heard for 0.5 s",
           2: "by the drone itself: run longer than 30 s", 3: "by the drone itself: high power for more than 4 s"}


def connect():
    drone = s.Drone()
    drone.open()
    if not drone.cf.param.toc.get_element_by_complete_name("motorGuard.hb"):
        drone.close()
        sys.exit("This firmware has no automatic stop.")
    drone.guard = {}
    log = LogConfig("guard", 100)
    log.add_variable("motorGuard.trip", "uint8_t")
    log.add_variable("motorGuard.runMs", "uint32_t")
    log.add_variable("motorGuard.spinDownMs", "uint32_t")
    drone.cf.log.add_config(log)
    log.data_received_cb.add_callback(lambda _t, d, _c: drone.guard.update(d))
    log.start()
    time.sleep(0.5)
    return drone


def report(drone):
    g = drone.guard
    print(f"Last run: {g['motorGuard.runMs'] / 1000:.2f} s, stopped {REASONS[g['motorGuard.trip']]}. "
          f"All motors at 0 RPM {g['motorGuard.spinDownMs'] / 1000:.2f} s later.")


def dry_test(drone):
    """Direct motor mode ON with command 0: the guard works, but nothing can turn."""
    param = drone.cf.param
    for beats, expected in ((0, 1), (20, 1), (None, 2)):
        for i in range(1, 5):
            drone.set(f"motorPowerSet.m{i}", 0)
        time.sleep(0.5)
        if any(int(param.get_value(f"motorPowerSet.m{i}")) for i in range(1, 5)):
            sys.exit("The motor command is not 0. Nothing was switched on.")
        drone.beat()
        start = time.time()
        drone.set("motorPowerSet.enable", 2)
        while time.time() - start < (32 if beats is None else 4):
            if beats is None or time.time() - start < beats * 0.1:
                drone.beat()
            time.sleep(0.02)
        g = drone.guard
        print("ok  " if g["motorGuard.trip"] == expected else "FAIL", f"heartbeats {beats}:", end=" ")
        report(drone)
        if any(d[p] for _, d in drone.rows for p in s.PWMS):
            print("FAIL: a motor got a command")
        drone.set("motorPowerSet.enable", 0)
        time.sleep(0.2)


if __name__ == "__main__":
    cflib.crtp.init_drivers()
    drone = connect()
    try:
        dry_test(drone) if "--dry-test" in sys.argv else report(drone)
    finally:
        drone.set("motorPowerSet.enable", 0)
        time.sleep(0.2)
        drone.close()
