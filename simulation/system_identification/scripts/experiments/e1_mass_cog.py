"""E1. Mass and center of mass: type in the scale readings. The drone is not connected.

Run:    python3 e1_mass_cog.py --config CFB-A
Input:  5 total masses, component masses, 3 readings R_f (front feet on the scale),
        3 readings R_l (left feet on the scale), and the foot distances a_x, a_y.
Output: data/E1_<config>_<time>_scale.json
"""
import argparse

import sysid_link as sl

PARTS = ["bare drone", "battery", "decks", "guards", "markers"]


def main(argv=None):
    args = sl.add_config_arg(argparse.ArgumentParser(description=__doc__)).parse_args(argv)
    ask = sl.console.ask_float
    print("Lift, zero and weigh again every time. All masses in grams.")
    masses = [ask(f"Total mass {i}/5 [g]: ", key="mass") for i in range(1, 6)]
    parts = {p: ask(f"Mass of {p} [g] (0 if not used): ", key=f"part {p}") for p in PARTS}
    print("Now two feet on the scale and two on the block, level. Place it anew every time.")
    front = [ask(f"R_f {i}/3, FRONT feet on the scale [g]: ", key="R_f") for i in range(1, 4)]
    left = [ask(f"R_l {i}/3, LEFT feet on the scale [g]: ", key="R_l") for i in range(1, 4)]
    a_x = ask("a_x, front to rear contact points [mm]: ", key="a_x")
    a_y = ask("a_y, left to right contact points [mm]: ", key="a_y")
    sl.save_info(sl.run_base("E1", args.config, "scale"), "E1", args.config,
                 masses_g=masses, parts_g=parts, R_f_g=front, R_l_g=left, a_x_mm=a_x, a_y_mm=a_y)


if __name__ == "__main__":
    sl.run_main(main)
