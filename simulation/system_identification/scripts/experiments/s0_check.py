"""S0. Is the drone ready for the experiments? No motor turns.

Run:    python3 s0_check.py                (the server runs with any yaml from config/)
Output: a printed list of OK / PROBLEM lines.
"""
import argparse

import sysid_link as sl


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flight", action="store_true", help="also check the flight topics")
    args = parser.parse_args(argv)
    link = sl.Link()
    topics = list(sl.TOPICS) if args.flight else ["motors", "imu"]
    rec = sl.Recorder(link, topics)

    def report(ok, text):
        print(("OK       " if ok else "PROBLEM  ") + text)

    sl.ensure_motors_off(link, rec)
    report(True, "motor override is off, the motors get no command")
    link.sleep(3)
    vbat = rec.latest("motors")["vbat_mV"]
    report(vbat > 3900, f"battery {vbat:.0f} mV (charge it below about 3900)")
    for topic in topics:
        report(rec.lost_percent(topic) < 5,
               f"topic {topic}: {rec.lost_percent(topic):.1f} % of samples lost")
    gyro = rec.latest("imu")
    report(abs(gyro["gyro_z_deg_s"]) < 2, "gyroscope is quiet")


if __name__ == "__main__":
    sl.run_main(main)
