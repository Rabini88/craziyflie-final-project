"""
The main loop. It glues everything together:

    trajectory -> controller -> mixer -> ODE physics (RK45) -> sensors -> EKF -> controller ...

ELI5: every 2 ms the drone's brain wakes up, looks at its best guess of
where it is, decides what to tell the motors, and goes back to sleep.
While it sleeps, the physics keeps running. We let scipy's solve_ivp
(Runge-Kutta 4(5), "RK45") compute those 2 ms of physics very accurately.
The motor commands stay fixed during the 2 ms (zero-order hold), just like
on the real drone.
"""
import time
import numpy as np
from scipy.integrate import solve_ivp

from .params import DroneParams, MellingerGains, SensorParams, EKFParams, SimConfig
from .dynamics import QuadrotorDynamics, IDX_P, IDX_V, IDX_Q, IDX_W, IDX_F
from .mixer import Mixer
from .controller_mellinger import MellingerController
from .sensors import Sensors
from .ekf import CrazyflieEKF
from .trajectory import Trajectory
from .rotations import quat_normalize


def run_simulation(cfg=None, drone=None, gains=None, sensors=None, ekf_params=None, verbose=True):
    cfg = cfg or SimConfig()
    drone = drone or DroneParams()
    gains = gains or MellingerGains()
    sensors = sensors or SensorParams()
    ekf_params = ekf_params or EKFParams()
    rng = np.random.default_rng(cfg.seed)

    dt = 1.0 / cfg.control_rate_hz
    n_steps = int(round(cfg.duration / dt))
    every_predict = int(round(cfg.control_rate_hz / ekf_params.predict_rate_hz))
    every_mocap = int(round(cfg.control_rate_hz / sensors.mocap_rate_hz))
    every_tof = int(round(cfg.control_rate_hz / sensors.tof_rate_hz))

    dyn = QuadrotorDynamics(drone)
    mixer = Mixer(drone)
    ctrl = MellingerController(drone, gains, dt)
    sens = Sensors(sensors, dyn, rng)
    traj = Trajectory(cfg.trajectory)
    x = dyn.initial_state()
    ekf = CrazyflieEKF(ekf_params, p0=x[IDX_P], q0=x[IDX_Q])

    log = {k: [] for k in ["t", "x", "ref_pos", "ref_vel", "est_pos", "est_vel", "est_q",
                           "est_std", "f_cmd", "thrust_cmd", "tau_cmd", "gyro", "acc"]}
    acc_sum, gyro_sum, n_imu = np.zeros(3), np.zeros(3), 0
    gyro = np.zeros(3)
    t_wall = time.perf_counter()

    for k in range(n_steps):
        t = k * dt

        # ---------------- sensors + estimator ----------------
        gyro, acc = sens.imu(x)
        acc_sum += acc
        gyro_sum += gyro
        n_imu += 1
        if k % every_predict == 0 and k > 0:
            ekf.predict(acc_sum / n_imu, gyro_sum / n_imu, n_imu * dt)
            acc_sum[:], gyro_sum[:], n_imu = 0.0, 0.0, 0
        if cfg.mocap_mode != "none" and k % every_mocap == 0:
            pos_m, q_m = sens.mocap(x)
            if cfg.mocap_mode == "pos":
                ekf.update_position(pos_m)
            elif cfg.mocap_mode == "pose":
                ekf.update_pose(pos_m, q_m)
            else:
                raise ValueError(cfg.mocap_mode)
        if cfg.use_tof and k % every_tof == 0:
            d = sens.tof(x)
            if d is not None and d > 0.02:   # ToF does not work when sitting on the floor
                ekf.update_tof(d)

        # ---------------- controller ----------------
        ref = traj(t)
        if cfg.use_ekf_in_loop:
            pos_c, vel_c, q_c, w_c = ekf.position, ekf.velocity_world, ekf.quaternion, gyro
        else:
            pos_c, vel_c, q_c, w_c = x[IDX_P], x[IDX_V], x[IDX_Q], x[IDX_W]
        thrust, tau = ctrl.compute(ref, pos_c, vel_c, q_c, w_c)
        f_cmd = mixer.wrench_to_forces(thrust, tau)

        # ---------------- log (before stepping the physics) ----------------
        log["t"].append(t)
        log["x"].append(x.copy())
        log["ref_pos"].append(ref.pos)
        log["ref_vel"].append(ref.vel)
        log["est_pos"].append(ekf.position)
        log["est_vel"].append(ekf.velocity_world)
        log["est_q"].append(ekf.quaternion)
        log["est_std"].append(ekf.std())
        log["f_cmd"].append(f_cmd)
        log["thrust_cmd"].append(thrust)
        log["tau_cmd"].append(tau)
        log["gyro"].append(gyro)
        log["acc"].append(acc)

        # ---------------- physics: integrate the ODE for one control period ----------------
        sol = solve_ivp(dyn.derivative, (t, t + dt), x, method="RK45",
                        args=(f_cmd,), rtol=cfg.rtol, atol=cfg.atol)
        if not sol.success:
            raise RuntimeError(f"ODE solver failed at t={t:.3f}: {sol.message}")
        x = sol.y[:, -1]
        x[IDX_Q] = quat_normalize(x[IDX_Q])      # keep |q| = 1
        if x[2] < 0.0:                            # floor
            x[2] = 0.0
            x[5] = max(x[5], 0.0)

        if not np.all(np.isfinite(x)):
            raise RuntimeError(f"state blew up at t={t:.3f}")

    out = {k: np.array(v) for k, v in log.items()}
    out["cfg"] = cfg
    out["drone"] = drone
    out["wall_time"] = time.perf_counter() - t_wall
    if verbose:
        print(f"simulated {cfg.duration:.1f} s in {out['wall_time']:.1f} s of computer time "
              f"(traj={cfg.trajectory}, mocap={cfg.mocap_mode}, ekf_in_loop={cfg.use_ekf_in_loop})")
    return out
