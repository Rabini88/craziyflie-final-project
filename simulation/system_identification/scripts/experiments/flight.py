"""Shared flight sequence for E6, E7 and E8: checks, arming, take-off, watching, landing.

Stop: Ctrl+C once = land now. Ctrl+C again while landing = motors off, it falls.
WARNING: if the radio or the server is lost in flight, the drone keeps hovering
by itself until the battery is low. A second person must be ready to catch it.
"""
import math

import sysid_link as sl

VBAT_START_MV, VBAT_LAND_MV = 3900, 3500


class Flight:
    """Gives the manoeuvre functions `cf`, `label`, `watch` and `origin`."""

    def __init__(self, link, recorder, box):
        self.link, self.cf, self.rec = link, link.cf, recorder
        self.box = box              # allowed distance from the origin in x, y, z [m]
        self.origin = None          # hover point (x, y, height) [m]

    def label(self, text):
        self.rec.label = text

    def position(self):
        p = self.rec.latest("posvel")
        return p["x_m"], p["y_m"], p["z_m"]

    def watch(self, seconds, check_box=True):
        """Wait, and raise SafetyStop if the drone leaves the box, sags or goes silent."""
        end = self.link.time() + seconds
        watches = [sl.Silence(self.link, self.rec, t) for t in ("motors", "posvel")]
        while self.link.time() < end:
            self.link.sleep(0.02)
            for w in watches:
                w.check()
            for axis, value, centre, limit in zip("xyz", self.position(), self.origin, self.box):
                if (check_box or axis != "z") and abs(value - centre) > limit:
                    raise sl.SafetyStop(f"The drone is {value - centre:+.2f} m from its point in {axis}.")
            vbat = self.rec.latest("motors")["vbat_mV"]
            if 0 < vbat < VBAT_LAND_MV:
                raise sl.SafetyStop(f"Battery {vbat:.0f} mV.")


def preflight(link, rec):
    """Check battery and state estimate on the ground."""
    sl.ensure_motors_off(link, rec)
    vbat = rec.latest("motors")["vbat_mV"]
    if vbat < VBAT_START_MV:
        raise sl.SafetyStop(f"Battery {vbat:.0f} mV. Start with a charged one.")
    link.cf.setParam("kalman.resetEstimation", 1)
    link.sleep(0.1)
    link.cf.setParam("kalman.resetEstimation", 0)
    link.sleep(2.0)
    first = len(rec.rows["posvel"])
    link.sleep(1.0)
    rows = rec.rows["posvel"][first:]
    if not rows:
        raise sl.SafetyStop("No position data.")
    spread = max(max(r[2 + i] for r in rows) - min(r[2 + i] for r in rows) for i in range(3))
    q = rec.latest("att")
    tilt = math.degrees(math.acos(max(-1, min(1, 1 - 2 * (q["qx"] ** 2 + q["qy"] ** 2)))))
    if spread > 0.05 or tilt > 10:
        raise sl.SafetyStop(f"The state estimate is not good on the ground (moves {spread:.3f} m, "
                            f"tilt {tilt:.0f} deg). Check the Flow deck or the motion capture.")


def fly(link, rec, manoeuvre, height, box):
    """Take off, run manoeuvre(flight), land and disarm. Returns "ok" or the reason of a stop."""
    preflight(link, rec)
    sl.console.confirm(f"THE DRONE WILL TAKE OFF to {height} m. Area free, glasses on, "
                       "second person ready.", "FLY")
    rec.flush()
    flight, cf = Flight(link, rec, box), link.cf
    status, flying = "ok", False
    try:
        cf.arm(True)
        link.sleep(1.5)
        if not cf.get_status().get("supervisor", 0) & sl.ARMED_BIT:
            raise sl.SafetyStop("The drone did not arm.")
        x, y, _ = flight.position()
        flight.origin = (x, y, height)
        flying = True
        flight.label("takeoff")
        cf.takeoff(targetHeight=height, duration=2.0)
        flight.watch(3.0, check_box=False)
        manoeuvre(flight)
    except KeyboardInterrupt:
        status = "stopped: Ctrl+C"
    except sl.SafetyStop as exc:
        status = f"stopped: {exc}"
    finally:
        print("Landing." if status == "ok" else f"Landing early, {status}")
        rec.label = "land"
        try:
            if flying:
                cf.land(targetHeight=0.02, duration=2.5)
                link.sleep(3.0)
            cf.arm(False)
            link.sleep(0.5)
        except KeyboardInterrupt:
            cf.emergency()
            link.sleep(0.5)
            print("EMERGENCY STOP sent. Restart the drone before the next flight.")
            status = "stopped: emergency"
    return status
