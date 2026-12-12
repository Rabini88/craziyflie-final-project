"""
Closed-loop Crazyflie sim with the real firmware EKF and the real firmware Lee controller.

    truth plant (cf_model.Quad, 1 kHz RK4)
        |-- IMU model (1 kHz, firmware LPF) --> EKF predict input
        |-- mocap model (100 Hz)            --> EKF update (extPos or extPose)
    firmware EKF (kalman_core.c)  -> state_t ---------\
    firmware Lee controller (controller_lee.c, 500 Hz) <-+-- filtered gyro
        -> thrust + torques -> firmware force/torque mixer -> motor commands -> plant

Predict-input modes (the question from the 2026-11-25 meeting):
    imu         firmware default: predict with measured acc (z only in flight) + gyro
    model       replace the measured acc.z with the THRUST MODEL: commanded motor thrust / mass
    model_full  also replace the gyro with body rates integrated from the commanded torques
In every mode the EKF math is unchanged; only what goes into kalmanCorePredict changes.

Examples
    python -m estimation.experiments.run_sim                                  # extPose, IMU predict, figure-8
    python -m estimation.experiments.run_sim --mocap extpos
    python -m estimation.experiments.run_sim --predict model --mass-error 0.05
    python -m estimation.experiments.run_sim --mocap extpos --yaw-error 30    # EKF starts with a 30 deg yaw error
"""
import argparse
from dataclasses import dataclass, field

import numpy as np

from estimation.experiments import cf_model as M
from estimation.crazyflie_ekf.firmware import FirmwareEKF as CrazyflieEKF, cf

DT = 0.001


# ---------------------------------------------------------------------------
# Reference trajectory: sit, take off to 1 m, hover, two figure-8s, hover
# ---------------------------------------------------------------------------
T_TAKEOFF, T_CLIMB, T_FIG8, FIG8_PERIOD, FIG8_LAPS = 1.0, 2.0, 5.0, 5.0, 2


def _smooth(s):
    s = np.clip(s, 0.0, 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)          # min-jerk 0 -> 1


def ref_position(t, size=1.0):
    z = 1.0 * _smooth((t - T_TAKEOFF) / T_CLIMB)
    tf = t - T_FIG8
    if tf <= 0 or tf >= FIG8_LAPS * FIG8_PERIOD:
        return np.array([0.0, 0.0, z])
    w = 2 * np.pi / FIG8_PERIOD
    amp = _smooth(tf / FIG8_PERIOD) * _smooth((FIG8_LAPS * FIG8_PERIOD - tf) / FIG8_PERIOD)
    return np.array([size * 0.8 * amp * np.sin(w * tf), size * 0.4 * amp * np.sin(2 * w * tf), z])


def reference(t, size=1.0, yaw_rate_dps=0.0):
    h = 1e-3
    p0, pp, pm = ref_position(t, size), ref_position(t + h, size), ref_position(t - h, size)
    vel = (pp - pm) / (2 * h)
    acc = (pp - 2 * p0 + pm) / h ** 2
    yaw = yaw_rate_dps * max(0.0, t - T_FIG8) if t < T_FIG8 + FIG8_LAPS * FIG8_PERIOD else \
        yaw_rate_dps * FIG8_LAPS * FIG8_PERIOD
    return p0, vel, acc, yaw


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------
@dataclass
class SimConfig:
    t_end: float = 17.0
    mocap: str = "extpose"            # "extpos", "extpose", or "none"
    predict: str = "imu"              # "imu", "model", "model_full"
    control_from: str = "ekf"         # "ekf" (realistic) or "truth"
    yaw_error_deg: float = 0.0        # EKF initial yaw minus true yaw
    yaw_rate_dps: float = 0.0         # spin during the figure-8 (helps extPos see yaw)
    traj_size: float = 1.0
    mass_error: float = 0.0           # model mass = true mass * (1 + mass_error)   [model modes]
    thrust_error: float = 0.0         # model thrust = commanded * (1 + thrust_error) [model modes]
    ekf_params: dict = field(default_factory=dict)   # kalmanCoreParams_t overrides (Q knobs)
    ext_pos_std: float = 0.01         # R for mocap position
    ext_quat_std: float = 4.5e-3      # R for mocap attitude
    imu: M.IMUNoise = field(default_factory=M.IMUNoise)
    mocap_noise: M.MocapNoise = field(default_factory=M.MocapNoise)
    plant: M.CFParams = field(default_factory=M.CFParams)
    log_csv: str = ""                 # if set, write the raw 1 kHz EKF inputs here (replay.py format)
    mocap_dropout: tuple = ()          # (t_start, t_end) [s]: no mocap reaches the EKF in this window
    seed: int = 1


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def yaw_of(R):
    return np.arctan2(R[1, 0], R[0, 0])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def truth_state_t(quad):
    """Package the TRUE state as a firmware state_t (for --control-from truth)."""
    s = cf.state_t()
    s.position.x, s.position.y, s.position.z = (float(v) for v in quad.p)
    s.velocity.x, s.velocity.y, s.velocity.z = (float(v) for v in quad.v)
    q = M.rot_to_quat_xyzw(quad.R)
    s.attitudeQuaternion.x, s.attitudeQuaternion.y, s.attitudeQuaternion.z, s.attitudeQuaternion.w = \
        (float(v) for v in q)
    R = quad.R
    s.attitude.roll = float(np.degrees(np.arctan2(R[2, 1], R[2, 2])))
    s.attitude.pitch = float(-np.degrees(-np.arcsin(np.clip(R[2, 0], -1, 1))))  # legacy: pitch inverted
    s.attitude.yaw = float(np.degrees(yaw_of(R)))
    return s


# ---------------------------------------------------------------------------
# The sim loop
# ---------------------------------------------------------------------------
def run(cfg: SimConfig, verbose=True):
    rng = np.random.default_rng(cfg.seed)
    P = cfg.plant
    quad = M.Quad(P)
    imu = M.IMU(cfg.imu, rng)
    mocap = M.Mocap(cfg.mocap_noise, rng)

    ekf_params = {"initialYaw": np.radians(cfg.yaw_error_deg), **cfg.ekf_params}
    ekf = CrazyflieEKF(ekf_params, ext_pos_std=cfg.ext_pos_std, ext_quat_std=cfg.ext_quat_std)

    ctrl = cf.controllerLee_t()
    cf.controllerLeeInit(ctrl)
    ctrl.mass = P.mass                      # controller knows the nominal mass
    control = cf.control_t()
    setpoint = cf.setpoint_t()
    setpoint.mode.x = setpoint.mode.y = setpoint.mode.z = cf.modeAbs
    setpoint.mode.yaw = cf.modeAbs
    sensors = cf.sensorData_t()

    # what the "model" predict modes believe
    m_model = P.mass * (1 + cfg.mass_error)
    W_model = np.zeros(3)

    f_cmd = np.zeros(4)
    raw = [] if cfg.log_csv else None
    thrust_prev = 0.0
    n = int(round(cfg.t_end / DT))
    keys = ("t", "p", "v", "R", "W", "p_est", "v_est", "R_est", "Pdiag", "f_cmd", "flying", "pd")
    H = {k: [] for k in keys}

    for k in range(n):
        t = k * DT
        tick = k + 1                                          # stabilizer tick (1 kHz)

        # ---- sensors ----
        acc_g, gyro_dps = imu.read(quad)
        flying = t >= T_TAKEOFF                               # supervisor: motors running

        # ---- what goes into the EKF predict ----
        acc_in, gyro_in = acc_g.copy(), gyro_dps.copy()
        if cfg.predict in ("model", "model_full") and flying:
            thrust_cmd = f_cmd.sum() * (1 + cfg.thrust_error)
            acc_in[2] = thrust_cmd / m_model / M.G            # thrust model, in g
        if cfg.predict == "model_full" and flying:
            _, tau = M.motor_wrench(f_cmd, P)
            W_model = W_model + DT * P.J_inv @ (tau - np.cross(W_model, P.J @ W_model))
            gyro_in = np.degrees(W_model)
        ekf.add_imu(acc_in, gyro_in)
        mocap_now = []

        # ---- mocap ----
        dropped = bool(cfg.mocap_dropout) and cfg.mocap_dropout[0] <= t < cfg.mocap_dropout[1]
        if cfg.mocap != "none":
            for pos, quat in mocap.poll(k, quad):
                if dropped:
                    continue
                mocap_now.append((pos, quat))
                if cfg.mocap == "extpos":
                    ekf.add_ext_pos(pos)
                else:
                    ekf.add_ext_pose(pos, quat)

        state = ekf.step(flying)

        # ---- controller (firmware Lee, runs itself at 500 Hz) ----
        pd, vd, ad, yawd = reference(t, cfg.traj_size, cfg.yaw_rate_dps)
        if flying:
            setpoint.position.x, setpoint.position.y, setpoint.position.z = (float(v) for v in pd)
            setpoint.velocity.x, setpoint.velocity.y, setpoint.velocity.z = (float(v) for v in vd)
            setpoint.acceleration.x, setpoint.acceleration.y, setpoint.acceleration.z = (float(v) for v in ad)
            setpoint.attitude.yaw = float(yawd)
            sensors.gyro.x, sensors.gyro.y, sensors.gyro.z = (float(v) for v in gyro_dps)
            st = state if cfg.control_from == "ekf" else truth_state_t(quad)
            cf.controllerLee(ctrl, control, setpoint, sensors, st, tick)
            f_cmd = M.mixer(control.thrustSi, np.array([control.torqueX, control.torqueY, control.torqueZ]), P)
        else:
            cf.controllerLeeReset(ctrl)
            f_cmd = np.zeros(4)

        if raw is not None:
            # thrust_N = what was commanded during the IMU sample just used (before this step's controller)
            raw.append((k, acc_g, gyro_dps, mocap_now[-1] if mocap_now else None, flying,
                        thrust_prev, ekf.position, ekf.quat_xyzw, quad.p.copy(), M.rot_to_quat_xyzw(quad.R)))
        thrust_prev = f_cmd.sum()

        # ---- physics ----
        quad.step(f_cmd, DT)

        # ---- log (every 5 ms) ----
        if k % 5 == 0:
            H["t"].append(t); H["p"].append(quad.p.copy()); H["v"].append(quad.v.copy())
            H["R"].append(quad.R.copy()); H["W"].append(quad.W.copy())
            H["p_est"].append(ekf.position); H["v_est"].append(ekf.velocity_world)
            H["R_est"].append(M.quat_xyzw_to_rot(ekf.quat_xyzw)); H["Pdiag"].append(ekf.P_diag)
            H["f_cmd"].append(f_cmd.copy()); H["flying"].append(flying); H["pd"].append(pd)

    H = {k: np.array(v) for k, v in H.items()}
    if raw is not None:
        write_log_csv(cfg.log_csv, raw)
    H["cfg"] = cfg
    H["n_resets"] = ekf.n_resets
    H["metrics"] = metrics(H)
    if verbose:
        print_metrics(H)
    return H


def write_log_csv(path, raw):
    import csv
    from replay import CSV_COLUMNS
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(CSV_COLUMNS)
        for k, acc, gyro, mc, flying, thrust, pe, qe, pt, qt in raw:
            mcv = list(mc[0]) + list(mc[1]) if mc is not None else [""] * 7
            w.writerow([k, *(f"{v:.7g}" for v in acc), *(f"{v:.7g}" for v in gyro),
                        *(f"{v:.7g}" if v != "" else "" for v in mcv), int(flying), f"{thrust:.7g}",
                        *(f"{v:.7g}" for v in pe), *(f"{v:.7g}" for v in qe),
                        *(f"{v:.7g}" for v in pt), *(f"{v:.7g}" for v in qt)])


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------
def errors(H):
    pos_err = H["p_est"] - H["p"]
    vel_err = H["v_est"] - H["v"]
    yaw_err = np.degrees(wrap(np.array([yaw_of(a) - yaw_of(b) for a, b in zip(H["R_est"], H["R"])])))
    tilt_err = np.degrees(np.arccos(np.clip(
        np.einsum("ni,ni->n", H["R_est"][:, :, 2], H["R"][:, :, 2]), -1, 1)))
    return pos_err, vel_err, yaw_err, tilt_err


def metrics(H, t_from=T_TAKEOFF + T_CLIMB):
    pos_err, vel_err, yaw_err, tilt_err = errors(H)
    w = H["t"] >= t_from
    sig = np.sqrt(np.maximum(H["Pdiag"][:, 0:3], 0))
    return dict(
        pos_rmse_mm=1000 * np.sqrt(np.mean(np.sum(pos_err[w] ** 2, axis=1))),
        vel_rmse_cms=100 * np.sqrt(np.mean(np.sum(vel_err[w] ** 2, axis=1))),
        tilt_rmse_deg=np.sqrt(np.mean(tilt_err[w] ** 2)),
        yaw_rmse_deg=np.sqrt(np.mean(yaw_err[w] ** 2)),
        yaw_final_deg=abs(yaw_err[-1]),
        tracking_rmse_mm=1000 * np.sqrt(np.mean(np.sum((H["p"] - H["pd"])[w] ** 2, axis=1))),
        pos_within_3sigma=float(np.mean(np.abs(pos_err[w]) <= 3 * sig[w])),
        ekf_resets=H["n_resets"],
    )


def print_metrics(H):
    c, m = H["cfg"], H["metrics"]
    print(f"mocap={c.mocap:8s} predict={c.predict:10s} control_from={c.control_from}")
    print(f"  position error RMSE   {m['pos_rmse_mm']:8.2f} mm")
    print(f"  velocity error RMSE   {m['vel_rmse_cms']:8.2f} cm/s")
    print(f"  tilt error RMSE       {m['tilt_rmse_deg']:8.3f} deg")
    print(f"  yaw error RMSE        {m['yaw_rmse_deg']:8.3f} deg  (final {m['yaw_final_deg']:.3f})")
    print(f"  tracking error RMSE   {m['tracking_rmse_mm']:8.2f} mm   (truth vs reference)")
    print(f"  pos err inside 3 sig  {100 * m['pos_within_3sigma']:8.1f} %   (filter consistency, ~99.7 if tuned)")
    print(f"  EKF resets            {m['ekf_resets']:8d}")


# ---------------------------------------------------------------------------
# Plot
# ---------------------------------------------------------------------------
def plot(H, title=None, path=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = H["t"]
    pos_err, vel_err, yaw_err, tilt_err = errors(H)
    sig = np.sqrt(np.maximum(H["Pdiag"], 0))
    fig, ax = plt.subplots(2, 3, figsize=(15, 8))
    c = H["cfg"]
    fig.suptitle(title or f"Firmware EKF in the loop: mocap={c.mocap}, predict={c.predict}")

    a = ax[0, 0]
    a.plot(H["p"][:, 0], H["p"][:, 1], label="truth")
    a.plot(H["p_est"][:, 0], H["p_est"][:, 1], "--", label="EKF")
    a.plot(H["pd"][:, 0], H["pd"][:, 1], ":", color="gray", label="reference")
    a.set_title("top view [m]"); a.axis("equal"); a.legend()

    a = ax[0, 1]
    for i, nm in enumerate("xyz"):
        a.plot(t, 1000 * pos_err[:, i], color=f"C{i}", label=f"e_{nm}")
        a.plot(t, 3000 * sig[:, i], color=f"C{i}", lw=0.6, ls=":")
        a.plot(t, -3000 * sig[:, i], color=f"C{i}", lw=0.6, ls=":")
    a.set_ylim(-15, 15)
    a.set_title("position error [mm], dotted = EKF's own 3-sigma"); a.legend()

    a = ax[0, 2]
    for i, nm in enumerate("xyz"):
        a.plot(t, 100 * vel_err[:, i], label=f"e_v{nm}")
    a.set_title("world velocity error [cm/s]"); a.legend()

    a = ax[1, 0]
    a.plot(t, tilt_err, label="tilt error")
    a.plot(t, yaw_err, label="yaw error")
    a.plot(t, 3 * np.degrees(sig[:, 8]), ":", color="C1", lw=0.8, label="yaw 3-sigma")
    a.plot(t, -3 * np.degrees(sig[:, 8]), ":", color="C1", lw=0.8)
    a.set_title("attitude error [deg]"); a.legend()

    a = ax[1, 1]
    a.semilogy(t, sig[:, 0:3], lw=1)
    a.semilogy(t, sig[:, 6:9], lw=1, ls="--")
    a.set_title("EKF std devs: pos [m] solid, att err [rad] dashed")
    a.legend(["x", "y", "z", "d0 roll", "d1 pitch", "d2 yaw"], fontsize=8)

    a = ax[1, 2]
    a.plot(t, H["f_cmd"])
    a.set_title("motor thrust commands [N]"); a.legend(["M1", "M2", "M3", "M4"], fontsize=8)
    for a in ax.flat[1:]:
        a.set_xlabel("t [s]"); a.grid(True, alpha=0.3)
    ax[0, 0].grid(True, alpha=0.3)
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=110)
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mocap", default="extpose", choices=["extpos", "extpose", "none"])
    ap.add_argument("--predict", default="imu", choices=["imu", "model", "model_full"])
    ap.add_argument("--control-from", default="ekf", choices=["ekf", "truth"])
    ap.add_argument("--yaw-error", type=float, default=0.0, help="initial EKF yaw error [deg]")
    ap.add_argument("--yaw-rate", type=float, default=0.0, help="yaw spin during figure-8 [deg/s]")
    ap.add_argument("--mass-error", type=float, default=0.0)
    ap.add_argument("--thrust-error", type=float, default=0.0)
    ap.add_argument("--mocap-latency", type=int, default=0, help="[ms]")
    ap.add_argument("--dropout", type=float, nargs=2, default=(), metavar=("T0", "T1"),
                    help="mocap outage window [s]")
    ap.add_argument("--t-end", type=float, default=17.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--log-csv", default="", help="also write the raw EKF inputs (replay.py format)")
    ap.add_argument("--out", default=None, help="save the plot here (png)")
    a = ap.parse_args()
    cfg = SimConfig(t_end=a.t_end, mocap=a.mocap, predict=a.predict, control_from=a.control_from,
                    yaw_error_deg=a.yaw_error, yaw_rate_dps=a.yaw_rate, mass_error=a.mass_error,
                    thrust_error=a.thrust_error, seed=a.seed, mocap_dropout=tuple(a.dropout), log_csv=a.log_csv,
                    mocap_noise=M.MocapNoise(latency_ms=a.mocap_latency))
    H = run(cfg)
    out = a.out or f"sim_{a.mocap}_{a.predict}.png"
    plot(H, path=out)
    print(f"plot saved to {out}")


if __name__ == "__main__":
    main()
