"""
Replay a recorded flight through the firmware EKF (offline), so Q/R and the predict
source can be re-tuned on real data without flying again.

Two input formats
-----------------
1) uSD-card deck log (best: every EKF input at full rate, exactly as the EKF saw it).
   Fly with the firmware's tools/usdlog/config_kalman.txt (events estAcceleration,
   estGyroscope, estPosition, estPose) plus, optionally, a periodic log of
   stateEstimate.x/y/z and stateEstimate.qx/qy/qz/qw to compare against the onboard result.
       python -m estimation.experiments.replay --usd log00 --mocap extpose

2) CSV, one row per millisecond (or per sample; rows sharing a timestamp are merged).
   Blank cells mean "no sample this row". Columns (any extra ones are ignored):
       timestamp_ms                    integer ms
       acc_x acc_y acc_z               g, body frame         (IMU, after the firmware LPF)
       gyro_x gyro_y gyro_z            deg/s, body frame
       mocap_x mocap_y mocap_z         m, world frame         (when a mocap sample arrives)
       mocap_qx mocap_qy mocap_qz mocap_qw                    (optional, needed for extPose)
       flying                          0/1                    (optional; else --takeoff/--land)
       thrust_N                        commanded total thrust (optional; needed for --predict model)
       onboard_x .. onboard_qw         onboard EKF estimate   (optional, for comparison)
       truth_x .. truth_qw             ground truth           (sim logs only)
   run_sim.py --log-csv writes exactly this format, which is how this script is tested.
       python -m estimation.experiments.replay --csv flight.csv --mocap extpos --param procNoiseAcc_xy=1.0

Note: cflib's radio logging tops out around 100 Hz, so a radio-logged CSV holds
averaged IMU data. It still replays (each sample is treated as one 1 ms sample),
but only a uSD log reproduces the onboard filter exactly.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

from estimation.crazyflie_ekf.firmware import FirmwareEKF as CrazyflieEKF

CSV_COLUMNS = (["timestamp_ms", "acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z",
                "mocap_x", "mocap_y", "mocap_z", "mocap_qx", "mocap_qy", "mocap_qz", "mocap_qw",
                "flying", "thrust_N"]
               + [f"onboard_{c}" for c in ("x", "y", "z", "qx", "qy", "qz", "qw")]
               + [f"truth_{c}" for c in ("x", "y", "z", "qx", "qy", "qz", "qw")])


# ---------------------------------------------------------------------------
# Readers: both return a list of events sorted by time:
#   (t_ms, "imu", acc_g, gyro_dps) / (t_ms, "pos", xyz) / (t_ms, "pose", xyz, q_xyzw)
#   (t_ms, "flying", bool) / (t_ms, "thrust", N) / (t_ms, "ref", name, xyz, q_xyzw)
# ---------------------------------------------------------------------------
def _f(row, k):
    v = row.get(k, "")
    return float(v) if v not in ("", None) else None


def read_csv(path):
    ev = []
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            t = int(float(row["timestamp_ms"]))
            acc = [_f(row, k) for k in ("acc_x", "acc_y", "acc_z")]
            gyr = [_f(row, k) for k in ("gyro_x", "gyro_y", "gyro_z")]
            if None not in acc and None not in gyr:
                ev.append((t, "imu", np.array(acc), np.array(gyr)))
            pos = [_f(row, k) for k in ("mocap_x", "mocap_y", "mocap_z")]
            q = [_f(row, k) for k in ("mocap_qx", "mocap_qy", "mocap_qz", "mocap_qw")]
            if None not in pos:
                ev.append((t, "pose" if None not in q else "pos", np.array(pos),
                           np.array(q) if None not in q else None))
            if _f(row, "flying") is not None:
                ev.append((t, "flying", bool(_f(row, "flying"))))
            if _f(row, "thrust_N") is not None:
                ev.append((t, "thrust", _f(row, "thrust_N")))
            for name in ("onboard", "truth"):
                p = [_f(row, f"{name}_{c}") for c in ("x", "y", "z")]
                qq = [_f(row, f"{name}_{c}") for c in ("qx", "qy", "qz", "qw")]
                if None not in p:
                    ev.append((t, "ref", name, np.array(p), np.array(qq) if None not in qq else None))
    ev.sort(key=lambda e: e[0])
    return ev


def read_usd(path):
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, os.path.join(here, "..", "crazyflie_ekf", "firmware", "build", "crazyflie-firmware", "tools", "usdlog"))
    import cfusdlog                                          # from the firmware checkout
    data = cfusdlog.decode(path)
    ev = []
    acc = data.get("estAcceleration", {})
    gyr = data.get("estGyroscope", {})
    # accelerometer and gyro arrive as separate events; pair each acc sample with the latest gyro
    gi, last_g = 0, np.zeros(3)
    gt = gyr.get("timestamp", [])
    for i, t in enumerate(acc.get("timestamp", [])):
        while gi < len(gt) and gt[gi] <= t:
            last_g = np.array([gyr["gyro.x"][gi], gyr["gyro.y"][gi], gyr["gyro.z"][gi]])
            gi += 1
        ev.append((int(t), "imu", np.array([acc["acc.x"][i], acc["acc.y"][i], acc["acc.z"][i]]), last_g))
    for key, kind in (("estPosition", "pos"), ("estPose", "pose")):
        d = data.get(key, {})
        for i, t in enumerate(d.get("timestamp", [])):
            p = np.array([d["locSrv.x"][i], d["locSrv.y"][i], d["locSrv.z"][i]])
            q = np.array([d[f"locSrv.q{c}"][i] for c in "xyzw"]) if kind == "pose" else None
            ev.append((int(t), kind, p, q))
    for key, d in data.items():                               # periodic log with the onboard estimate
        if "stateEstimate.x" in d:
            for i, t in enumerate(d["timestamp"]):
                p = np.array([d[f"stateEstimate.{c}"][i] for c in "xyz"])
                q = (np.array([d[f"stateEstimate.q{c}"][i] for c in "xyzw"])
                     if "stateEstimate.qw" in d else None)
                ev.append((int(t), "ref", "onboard", p, q))
    ev.sort(key=lambda e: e[0])
    return ev


# ---------------------------------------------------------------------------
# Replay
# ---------------------------------------------------------------------------
def replay(events, mocap="extpose", predict="imu", params=None, ext_pos_std=0.01, ext_quat_std=4.5e-3,
           mass=0.0393, takeoff_ms=None, land_ms=None):
    """Feed events through the firmware EKF, 1 ms at a time. Returns a dict of arrays."""
    t0, t1 = events[0][0], events[-1][0]
    ekf = CrazyflieEKF(params, ext_pos_std=ext_pos_std, ext_quat_std=ext_quat_std, start_ms=t0)
    flying, thrust = False, None
    out = {"t": [], "p_est": [], "q_est": [], "Pdiag": [], "ref": {}}
    i = 0
    for now in range(t0, t1 + 1):
        while i < len(events) and events[i][0] <= now:
            e = events[i]; i += 1
            kind = e[1]
            if kind == "flying":
                flying = e[2]
            elif kind == "thrust":
                thrust = e[2]
            elif kind == "imu":
                acc = e[2].copy()
                if predict == "model" and flying and thrust is not None:
                    acc[2] = thrust / mass / 9.81
                ekf.add_imu(acc, e[3])
            elif kind in ("pos", "pose") and mocap != "none":
                if mocap == "extpose" and kind == "pose":
                    ekf.add_ext_pose(e[2], e[3])
                else:
                    ekf.add_ext_pos(e[2])
            elif kind == "ref":
                out["ref"].setdefault(e[2], []).append((e[0], e[3], e[4]))
        if takeoff_ms is not None:
            flying = (now >= takeoff_ms) and (land_ms is None or now < land_ms)
        ekf.step(flying)
        out["t"].append(now)
        out["p_est"].append(ekf.position)
        out["q_est"].append(ekf.quat_xyzw)
        out["Pdiag"].append(ekf.P_diag)
    for k in ("t", "p_est", "q_est", "Pdiag"):
        out[k] = np.array(out[k])
    out["t"] = (out["t"] - t0) / 1000.0
    out["t0_ms"] = t0
    return out


def _yaw(q):
    x, y, z, w = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def compare(out):
    """Position/yaw difference between the replayed estimate and each reference stream."""
    res = {}
    for name, rows in out["ref"].items():
        idx = np.array([r[0] for r in rows]) - out["t0_ms"]
        idx = np.clip(idx, 0, len(out["t"]) - 1)
        p_ref = np.array([r[1] for r in rows])
        dp = out["p_est"][idx] - p_ref
        r = dict(pos_rms_mm=1000 * float(np.sqrt(np.mean(np.sum(dp ** 2, axis=1)))),
                 pos_max_mm=1000 * float(np.max(np.linalg.norm(dp, axis=1))))
        if rows[0][2] is not None:
            dy = [((_yaw(out["q_est"][j]) - _yaw(r_[2]) + 180) % 360) - 180 for j, r_ in zip(idx, rows)]
            r["yaw_rms_deg"] = float(np.sqrt(np.mean(np.square(dy))))
        res[name] = r
    return res


def plot(out, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(15, 4))
    for i, c in enumerate("xyz"):
        ax[i].plot(out["t"], out["p_est"][:, i], label="replayed EKF")
        for j, (name, rows) in enumerate(out["ref"].items()):
            tt = (np.array([r[0] for r in rows]) - out["t0_ms"]) / 1000.0
            ax[i].plot(tt, [r[1][i] for r in rows], "--", lw=1, label=name)
        ax[i].set_title(f"{c} [m]"); ax[i].set_xlabel("t [s]"); ax[i].grid(alpha=.3); ax[i].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(path, dpi=110)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--csv")
    src.add_argument("--usd")
    ap.add_argument("--mocap", default="extpose", choices=["extpos", "extpose", "none"])
    ap.add_argument("--predict", default="imu", choices=["imu", "model"])
    ap.add_argument("--param", action="append", default=[], help="EKF param override, e.g. procNoiseAcc_xy=1.0")
    ap.add_argument("--ext-pos-std", type=float, default=0.01)
    ap.add_argument("--ext-quat-std", type=float, default=4.5e-3)
    ap.add_argument("--mass", type=float, default=0.0393, help="for --predict model [kg]")
    ap.add_argument("--takeoff", type=float, help="takeoff time [s from log start], if the log has no 'flying'")
    ap.add_argument("--land", type=float)
    ap.add_argument("--out", default="replay.png")
    a = ap.parse_args()

    ev = read_csv(a.csv) if a.csv else read_usd(a.usd)
    params = {k: float(v) for k, v in (p.split("=") for p in a.param)}
    t0 = ev[0][0]
    out = replay(ev, a.mocap, a.predict, params, a.ext_pos_std, a.ext_quat_std, a.mass,
                 takeoff_ms=None if a.takeoff is None else t0 + int(1000 * a.takeoff),
                 land_ms=None if a.land is None else t0 + int(1000 * a.land))
    for name, r in compare(out).items():
        print(f"replayed EKF vs {name}: " + ", ".join(f"{k}={v:.3f}" for k, v in r.items()))
    plot(out, a.out)
    print(f"plot saved to {a.out}")


if __name__ == "__main__":
    main()
