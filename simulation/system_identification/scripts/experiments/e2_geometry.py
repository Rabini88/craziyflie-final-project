"""E2. Geometry: type in the caliper readings. The drone is not connected.

Run:    python3 e2_geometry.py --config CFB-A
Input:  shaft diameter, then outer-edge distances W (Figure 4) and propeller diameters.
Output: data/E2_<config>_<time>_calipers.json
"""
import argparse

import sysid_link as sl

DISTANCES = {"d13": "diagonal M1 to M3", "d24": "diagonal M2 to M4",
             "sx_left": "side M4 to M3", "sx_right": "side M1 to M2",
             "sy_front": "side M4 to M1", "sy_rear": "side M3 to M2"}


def main(argv=None):
    args = sl.add_config_arg(argparse.ArgumentParser(description=__doc__)).parse_args(argv)
    ask = sl.console.ask_float
    shaft = ask("Shaft diameter D_s [mm]: ", key="shaft")
    outer = {k: [ask(f"{text}, outer edges, {i}/3 [mm]: ", key=k) for i in range(1, 4)]
             for k, text in DISTANCES.items()}
    props = {f"prop{m}": [ask(f"Propeller {m} tip to tip, {i}/3 [mm]: ", key="prop")
                          for i in range(1, 4)] for m in range(1, 5)}
    sl.save_info(sl.run_base("E2", args.config, "calipers"), "E2", args.config,
                 shaft_mm=shaft, outer_mm=outer, prop_diameter_mm=props)


if __name__ == "__main__":
    sl.run_main(main)
