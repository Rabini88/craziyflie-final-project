"""Shared helpers for the analysis scripts: reading runs, statistics, saving results.

Real data:       ../../data/      -> ../../results/<config>/
Simulated data:  ../../data_sim/  -> ../../results_sim/<config>/   (option --sim)
The two are never mixed. To leave out a bad run, move its files to data/rejected/.
"""
import argparse
import csv
import json
import sys
from datetime import date
from pathlib import Path

import matplotlib
import numpy as np
from scipy import stats

matplotlib.use("Agg")
import matplotlib.pyplot as plt     # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
G = 9.81
RPM_TO_RAD_S = 2 * np.pi / 60
RPM_INVALID = 65535


class Analysis:
    """The state of one analysis run: which data, which results file, which checks failed."""

    def __init__(self, experiment, config, sim):
        self.experiment, self.config, self.sim = experiment, config, sim
        self.data_dir = ROOT / ("data_sim" if sim else "data")
        self.out_dir = ROOT / ("results_sim" if sim else "results") / config
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.path = self.out_dir / "params.json"
        self.params = json.loads(self.path.read_text(encoding="utf-8")) if self.path.exists() else {}
        truth = self.data_dir / f"truth_{config}.json"
        self.truth = json.loads(truth.read_text(encoding="utf-8")) if sim and truth.exists() else {}
        print(f"\n=== {experiment}, configuration {config}" + (" (SIMULATED DATA)" if sim else ""))

    def runs(self):
        """All good runs of this experiment, as (info, base path), oldest first."""
        good = []
        for path in sorted(self.data_dir.glob(f"{self.experiment}_{self.config}_*.json")):
            info = json.loads(path.read_text(encoding="utf-8"))
            if info["status"] == "ok":
                good.append((info, str(path)[:-5]))
            else:
                print(f"skipped {path.name}: {info['status']}")
        if not good:
            raise SystemExit(f"No good {self.experiment} runs for {self.config} in {self.data_dir}.")
        return good

    def need(self, name):
        """A parameter from an earlier experiment."""
        if name not in self.params:
            raise SystemExit(f"{self.experiment} needs {name}. Analyse the earlier experiments first.")
        return self.params[name]["value"]

    def relative_error(self, name):
        """Relative 95 % half width of an earlier result (0 if it is unknown)."""
        return (self.params[name]["ci95"] or 0) / abs(self.need(name))

    def save(self, name, value, ci95, unit, n):
        """Store one parameter in params.json and print it."""
        value, ci95 = float(value), float(ci95)
        known = np.isfinite(ci95)                               # one repeat gives no interval
        self.params[name] = {"value": value, "ci95": ci95 if known else None, "unit": unit, "n": int(n),
                             "experiment": self.experiment, "date": date.today().isoformat(),
                             "source": "simulation" if self.sim else "measurement"}
        self.path.write_text(json.dumps(self.params, indent=2), encoding="utf-8")
        interval = f"{ci95:.1e}" if known else "?"
        line = f"  {name:9s} = {value:+.4e} +- {interval} {unit}  (n = {n})"
        true = self.truth.get(name)
        if true:
            line += f"   true {true:+.4e}, error {100 * (value / true - 1):+.1f} %"
        print(line)

    def plot(self, figure, name):
        figure.tight_layout()
        figure.savefig(self.out_dir / f"{self.experiment}_{name}.png", dpi=130)
        plt.close(figure)


def check(ok, text):
    """Print a check of the protocol. A WARN is a reason to look, not to delete data."""
    print(("  ok    " if ok else "  WARN  ") + text)
    return ok


def start(experiment, doc, argv=None):
    """Read the command line of an analysis script."""
    parser = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", required=True, help="name of the drone configuration")
    parser.add_argument("--sim", action="store_true", help="use the simulated data")
    args = parser.parse_args(argv)
    return Analysis(experiment, args.config, args.sim)


def read_csv(path):
    """CSV file -> {column: array}. The label column stays text."""
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f))
    if len(rows) < 2:
        raise SystemExit(f"{path} is empty.")
    out = {}
    for name, column in zip(rows[0], zip(*rows[1:])):
        out[name] = np.array(column) if name in ("label", "sweep") else np.array(column, float)
    return out


def speeds(motors):
    """Rotor speeds [rad/s], N x 4, NaN where the firmware had no value."""
    n = np.column_stack([motors[f"n{i}_rpm"] for i in range(1, 5)])
    return np.where(n == RPM_INVALID, np.nan, n) * RPM_TO_RAD_S


def fill(t, values):
    """Interpolate over NaN samples, column by column."""
    values = values.copy()
    for i in range(values.shape[1]):
        good = np.isfinite(values[:, i])
        values[:, i] = np.interp(t, t[good], values[good, i])
    return values


def resample(t_new, t, values):
    """Linear interpolation of N x k values to a new time base."""
    return np.column_stack([np.interp(t_new, t, column) for column in np.asarray(values).T])


def t95(n):
    return stats.t.ppf(0.975, n - 1)


def mean_ci(values):
    """Mean and half width of its 95 % confidence interval (section 3.5)."""
    values = np.asarray(values, float)
    n = len(values)
    if n < 2:
        return float(values.mean()), float("nan")
    return float(values.mean()), float(t95(n) * values.std(ddof=1) / np.sqrt(n))


def least_squares(X, y):
    """Linear regression y = X b. Returns b, its 95 % half widths, and R^2."""
    b, *_ = np.linalg.lstsq(X, y, rcond=None)
    residual = y - X @ b
    dof = max(1, len(y) - X.shape[1])
    cov = np.linalg.inv(X.T @ X) * (residual @ residual) / dof
    r2 = 1 - (residual @ residual) / np.sum((y - y.mean()) ** 2)
    return b, stats.t.ppf(0.975, dof) * np.sqrt(np.diag(cov)), float(r2)


def rotations(att):
    """Logged quaternions -> rotation matrices body -> world, N x 3 x 3."""
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat(np.column_stack([att[k] for k in ("qx", "qy", "qz", "qw")])).as_matrix()


def add_simulation_path():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "simulation"))
