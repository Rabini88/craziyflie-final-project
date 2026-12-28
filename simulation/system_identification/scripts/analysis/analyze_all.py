"""Run every analysis that has data, in the right order, and print one summary table.

Run: python analyze_all.py --config CFB-A          real data
     python analyze_all.py --config SIM --sim      simulated data, compared with the true values
"""
import importlib

import common as c

# parameter -> published CFB values (protocol section 2.4), only to detect gross errors
PUBLISHED = {"m": "0.040 to 0.045", "ell": "0.0354", "I_xx": "1.8e-5 to 3.3e-5", "I_yy": "2.4e-5 to 3.6e-5",
             "I_zz": "3.0e-5 to 5.9e-5", "k_F": "3.7e-8 to 4.2e-8", "c_0": "310", "c_1": "630",
             "f_max": "0.3 at most", "tau_m": "0.050 to 0.065", "k_M": "0.8e-10 to 2.4e-10", "J_m": "5e-8"}


def main(argv=None):
    a = c.start("all", __doc__, argv)
    arguments = ["--config", a.config] + (["--sim"] if a.sim else [])
    problems = []
    for number in range(1, 10):
        name = f"e{number}"
        if not list(a.data_dir.glob(f"E{number}_{a.config}_*.json")):
            print(f"\n=== E{number}: no data")
            continue
        try:
            importlib.import_module(f"analyze_{name}").main(arguments)
        except (SystemExit, ImportError) as exc:
            print(f"  NOT DONE: {exc}")
            problems.append(f"E{number}: {exc}")

    params = c.Analysis("Summary", a.config, a.sim)
    print(f"\n{'':12s} {'value':>12s} {'+- 95 %':>9s}  {'unit':15s} " + ("true value" if a.sim else "published"))
    for name, item in params.params.items():
        if name.startswith(("gyro", "acc")):
            continue
        other = f"{params.truth[name]:.4g}" if name in params.truth else "" if a.sim else PUBLISHED.get(name, "")
        interval = "?" if item["ci95"] is None else f"{item['ci95']:.1g}"
        print(f"{name:12s} {item['value']:12.4g} {interval:>9s}  {item['unit']:15s} {other}")
    print(f"\nSaved in {params.path}")
    for text in problems:
        print("NOT DONE", text)


if __name__ == "__main__":
    main()
