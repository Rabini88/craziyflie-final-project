"""E3. Bifilar pendulum. No motor turns.

Run:    python3 e3_pendulum.py --config CFB-A --position rod   (first: checks the method, no drone)
        python3 e3_pendulum.py --config CFB-A --position A     (then B, C)
        Server for A, B, C: crazyflies_bench.yaml
Input:  position A (nose up, Ixx), B (left side up, Iyy), C (upside down, Izz),
        and the thread distances d and lengths L, asked at every hanging.
Output: per release one *_imu.csv (100 Hz, 30 s) and one .json with d and L.
Limits: the angular rate must stay below 45 deg/s (small angles).
"""
import argparse

import sysid_link as sl

AXIS = {"A": "x", "B": "y", "C": "z"}
MAX_RATE = 45.0     # deg/s
REHANG_AFTER = 3


def ask_hanging():
    """Measure the threads. Returns {name: mm}."""
    ask = sl.console.ask_float
    hanging = {"d_top_mm": ask("d between the threads at the TOP [mm]: ", key="d"),
               "d_bottom_mm": ask("d between the threads at the BOTTOM [mm]: ", key="d"),
               "L_left_mm": ask("Free length of the LEFT thread [mm]: ", key="L"),
               "L_right_mm": ask("Free length of the RIGHT thread [mm]: ", key="L")}
    if abs(hanging["d_top_mm"] - hanging["d_bottom_mm"]) > 0.5:
        print("WARNING: d differs by more than 0.5 mm. The threads are not parallel.")
    if abs(hanging["L_left_mm"] - hanging["L_right_mm"]) > 1.0:
        print("WARNING: L differs by more than 1 mm.")
    return hanging


def rod_check(config):
    """Reference rod: 30 oscillations on film, no drone."""
    ask = sl.console.ask_float
    hanging = ask_hanging()
    rod = {"rod_mass_g": ask("Rod mass M [g]: ", key="rod_mass"),
           "rod_length_mm": ask("Rod length [mm]: ", key="rod_length"),
           "rod_diameter_mm": ask("Rod diameter [mm]: ", key="rod_diameter")}
    sl.console.wait_enter("Twist gently, release, film 30 full oscillations. Press Enter.",
                          key="release")
    rod.update({"fps": ask("Film rate [frames/s]: ", key="fps"),
                "frame_start": ask("Frame number at the first peak: ", key="frame_start"),
                "frame_end": ask("Frame number at the same peak, 30 oscillations later: ",
                                 key="frame_end"),
                "oscillations": 30})
    sl.save_info(sl.run_base("E3", config, "rod"), "E3", config, position="rod",
                 **hanging, **rod)


def main(argv=None):
    parser = sl.add_config_arg(argparse.ArgumentParser(description=__doc__))
    parser.add_argument("--position", required=True, choices=["rod", *AXIS])
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args(argv)
    if args.position == "rod":
        return rod_check(args.config)

    link = sl.Link()
    rec = sl.Recorder(link, ["motors", "imu"])
    sl.ensure_motors_off(link, rec)
    column = f"gyro_{AXIS[args.position]}_deg_s"
    hanging, photo = ask_hanging(), {}
    if args.position == "A":
        print("Side photograph, at the drone's eye level (for z_CoG).")
        photo["photo_angle_deg"] = sl.console.ask_float(
            "Angle between the plane of the motor mounts and the vertical [deg]. "
            "Positive if the vertical through the threads passes ABOVE the mount plane "
            "(on the battery / +z side): ", key="photo_angle")

    repeat = 1
    while repeat <= args.repeats:
        if repeat == REHANG_AFTER + 1:
            sl.console.wait_enter("Take the drone down, hang it again, then press Enter.", key="rehang")
            hanging = ask_hanging()
        sl.console.wait_enter(f"\nRelease {repeat}/{args.repeats}: twist 5 to 10 deg, release, wait "
                              "for the sideways swing to stop, then press Enter.", key="release")
        rec.flush()
        rec.label = f"R{repeat}"
        link.sleep(args.seconds)
        rec.label = ""
        samples = rec.select("imu", f"R{repeat}")
        peak = max((abs(s[column]) for s in samples), default=0)
        if peak > MAX_RATE:
            print(f"Peak rate {peak:.1f} deg/s: TOO FAST. Not saved, repeat this release.")
            continue
        print(f"Peak rate {peak:.1f} deg/s: OK")
        base = sl.run_base("E3", args.config, f"{args.position}{repeat}")
        sl.write_csv(f"{base}_imu.csv", ["t_ms", "label"] + sl.TOPICS["imu"],
                     [list(s.values()) for s in samples])
        sl.save_info(base, "E3", args.config, position=args.position, repeat=repeat,
                     peak_deg_s=peak, **hanging, **photo)
        repeat += 1


if __name__ == "__main__":
    sl.run_main(main)
