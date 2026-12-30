"""Slow motor check for the Crazyflie 2.1 Brushless. One spin, PWM 7000, 3 seconds.

  slow_spin.py --check   connect and read the sensors. No motor turns.
  slow_spin.py           the same checks, then a 3 s spin after you type SPIN.
  slow_spin.py --stop    connect and switch the motors off.

Ctrl+C stops the motors at any time while the radio works. If the radio link is
lost, the script keeps reconnecting until it has switched the motors off.
PWM 7000 is Bitcraze's own idle speed for armed motors (hover is about 35000).
"""
import argparse
import logging
import signal
import sys
import threading
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig

URI = "radio://0/80/2M/E7E7E7E7E7"
PWM, SPIN_S = 7000, 3.0
PWMS = [f"motor.m{i}" for i in range(1, 5)]
RPMS = [f"motor.m{i}_rpm" for i in range(1, 5)]
logging.basicConfig(level=logging.CRITICAL)


class Drone:
    def __init__(self):
        self.cf = Crazyflie(rw_cache="/home/user1/crazyflie-e4-stop/cache")
        self.ready, self.lost = threading.Event(), threading.Event()
        self.rows, self.acc, self.last = [], None, 0.0
        self.beat_no, self.beat_time = 0, 0.0
        self.cf.fully_connected.add_callback(lambda _u: self.ready.set())
        for signal_ in (self.cf.connection_failed, self.cf.connection_lost):
            signal_.add_callback(lambda _u, _m: self.lost.set())

    def open(self, timeout=20):
        self.cf.open_link(URI)
        end = time.time() + timeout
        while not self.ready.wait(0.05):
            if self.lost.is_set() or time.time() > end:
                raise ConnectionError("the drone does not answer")
        motors, imu = LogConfig("motors", 20), LogConfig("imu", 100)
        for name in PWMS + RPMS + ["pm.vbatMV"]:
            motors.add_variable(name, "uint16_t")
        for axis in "xyz":
            imu.add_variable(f"acc.{axis}", "float")
        self.cf.log.add_config(motors)
        self.cf.log.add_config(imu)
        motors.data_received_cb.add_callback(self._motors)
        imu.data_received_cb.add_callback(lambda _t, d, _c: setattr(self, "acc", d))
        motors.start()
        imu.start()
        end = time.time() + 3
        while not self.rows or self.acc is None:
            if time.time() > end:
                raise ConnectionError("no data from the drone")
            time.sleep(0.02)

    def _motors(self, _t, data, _c):
        self.last = time.time()
        self.rows.append((self.last, data))

    def beat(self):
        """Heartbeat for our firmware with the automatic stop. Nothing on standard firmware."""
        now = time.time()
        if now - self.beat_time >= 0.1 and self.cf.param.toc.get_element_by_complete_name("motorGuard.hb"):
            self.beat_no, self.beat_time = (self.beat_no + 1) % 256, now
            self.set("motorGuard.hb", self.beat_no)

    def set(self, name, value):
        self.cf.param.set_value(name, value)

    def stop_motors(self, seconds=3):
        """Send 'off' until the drone reports command 0 on all motors."""
        end = time.time() + seconds
        while time.time() < end and not self.lost.is_set():
            self.set("motorPowerSet.enable", 0)
            sent = time.time()
            time.sleep(0.15)
            new = [d for t, d in self.rows if t > sent + 0.05]
            if len(new) >= 3 and all(d[p] == 0 for d in new[-3:] for p in PWMS):
                return True
        return False

    def close(self):
        try:
            self.cf.close_link()
        except Exception:
            pass


def force_stop(drone):
    """Do not return before the motors are confirmed off."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        while True:
            try:
                if drone.stop_motors():
                    print("STOPPED: the drone reports command 0 on all four motors.")
                    return
            except Exception:
                pass
            print("\aSTOP NOT CONFIRMED. Stay clear. Plug the Crazyradio in. Trying again ...", flush=True)
            drone.close()
            time.sleep(0.5)
            drone = Drone()
            try:
                drone.open()
            except Exception:
                pass
    finally:
        drone.close()


def check(drone):
    time.sleep(1)
    data, acc = drone.rows[-1][1], drone.acc
    size = sum(v * v for v in acc.values()) ** 0.5
    enable = int(drone.cf.param.get_value("motorPowerSet.enable"))
    print(f"battery {data['pm.vbatMV']} mV, acc x y z = " + " ".join(f"{v:+.2f}" for v in acc.values()) + " g")
    print("motor command", [data[p] for p in PWMS], " override", enable)
    problems = []
    if not 0.8 < size < 1.2:
        problems.append("the sensors are not calibrated yet: keep the rig still, then switch the drone off and on")
    if data["pm.vbatMV"] < 3700:
        problems.append("battery below 3.7 V: charge or change it")
    if enable or any(data[p] for p in PWMS):
        problems.append("the motors already have a command")
    for text in problems:
        print("PROBLEM:", text)
    return not problems


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true")
    group.add_argument("--stop", action="store_true")
    args = parser.parse_args()
    cflib.crtp.init_drivers()
    drone = Drone()
    if args.stop:
        try:
            drone.open()
        except Exception as exc:
            print(exc)
        return force_stop(drone)
    started = False
    try:
        drone.open()
        if not check(drone):
            return 1
        if args.check:
            print("Check OK. No motor was started.")
            return 0
        print(f"\nPROPELLERS WILL TURN slowly for {SPIN_S:.0f} s. Hands and cables clear, glasses on.")
        if input("Type SPIN to start, anything else to cancel: ").strip() != "SPIN":
            print("Cancelled.")
            return 0
        if time.time() - drone.last > 0.5:
            print("Cancelled: no fresh data from the drone.")
            return 1
        drone.set("motorPowerSet.m1", PWM)
        time.sleep(0.2)
        begin = time.time()
        started = True
        drone.set("motorPowerSet.enable", 2)
        while time.time() - begin < SPIN_S:
            time.sleep(0.02)
            drone.beat()
            if drone.lost.is_set() or time.time() - drone.last > 0.5:
                print("Lost the drone.")
                break
    except KeyboardInterrupt:
        print("\nCtrl+C")
    except ConnectionError as exc:
        print("Could not connect:", exc)
        return 1
    finally:
        if started:
            force_stop(drone)
        else:
            drone.close()
    if started:
        turning = [d for t, d in drone.rows if t > begin + 1 and d[PWMS[0]] == PWM]
        for i, name in enumerate(RPMS, 1):
            speeds = [d[name] for d in turning if d[name] != 65535]
            up = [t - begin for t, d in drone.rows if t > begin and 1000 <= d[name] != 65535]
            print(f"M{i}: " + (f"{sum(speeds) / len(speeds):.0f} RPM" if speeds else "no speed reported")
                  + (f", turning after {up[0]:.2f} s" if up else ", did NOT start"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
