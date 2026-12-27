"""
Example: fly the team's Lee controller (navigation/se3_simulation.py, Amit) on the EKF estimate.

The original sim calls   controller.compute(t, x, v, R, Omega)   with the TRUE state.
Here the only change is that those four come from the Crazyflie EKF instead:

    est = sim_estimator.update(t, x, v, R, Omega, is_flying=True)
    f, M = controller.compute(t, est.x, est.v, est.R, est.Omega)

That sim uses Lee's z-down convention, so SimEstimator(frame="zdown") converts at the boundary.
It also uses the paper's 4.34 kg drone, which shows the estimator doesn't care which vehicle it is.

Run from the repo root:
    python -m estimation.examples.se3_helix_on_estimate            # prints errors, saves a plot
Inputs: none (Lee 2010 Case I helix, 10 s). Outputs: estimation/examples/se3_helix_on_estimate.png
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "navigation"))
import se3_simulation as se3                                     # noqa: E402  (team code, unchanged)

from estimation.crazyflie_ekf import SimEstimator                # noqa: E402

DT = 0.002          # sim and control step [s] (500 Hz); the EKF ticks twice per step


def run(use_estimate, t_final=10.0, seed=0):
    params = se3.QuadrotorParams()
    gains = se3.ControllerGains.paper_case_1(params.m)
    traj = se3.HelixTrajectory()
    ctrl = se3.GeometricController(params, gains, traj)
    dyn = se3.QuadrotorDynamics(params)
    est = SimEstimator(frame="zdown", mocap_mode="extpose", seed=seed)

    y = dyn.pack(np.zeros(3), np.zeros(3), np.eye(3), np.zeros(3))
    log = {"t": [], "x": [], "x_est": [], "x_des": []}
    for k in range(int(round(t_final / DT))):
        t = k * DT
        x, v, R, Om = dyn.unpack(y)
        e = est.update(t, x, v, R, Om, is_flying=True)
        if use_estimate:
            f, M = ctrl.compute(t, e.x, e.v, e.R, e.Omega)
        else:
            f, M = ctrl.compute(t, x, v, R, Om)
        # fixed-step RK4 on the team's own equations of motion
        k1 = dyn.derivatives(y, f, M)
        k2 = dyn.derivatives(y + DT / 2 * k1, f, M)
        k3 = dyn.derivatives(y + DT / 2 * k2, f, M)
        k4 = dyn.derivatives(y + DT * k3, f, M)
        y = y + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        y[6:15] = se3.project_SO3(y[6:15].reshape(3, 3)).ravel()
        log["t"].append(t); log["x"].append(x.copy()); log["x_est"].append(e.x.copy())
        log["x_des"].append(traj(t).x)
    return {k: np.array(v) for k, v in log.items()}


def main():
    truth = run(use_estimate=False)
    ekf = run(use_estimate=True)
    after = ekf["t"] >= 3.0
    est_err = np.linalg.norm(ekf["x_est"] - ekf["x"], axis=1)[after]
    trk_truth = np.linalg.norm(truth["x"] - truth["x_des"], axis=1)[after]
    trk_ekf = np.linalg.norm(ekf["x"] - ekf["x_des"], axis=1)[after]
    print("Lee 2010 Case I helix, t = 3..10 s")
    print(f"  estimate error (EKF vs truth) RMS   {1000 * np.sqrt(np.mean(est_err ** 2)):.2f} mm")
    print(f"  tracking error, controller on truth  {1000 * np.sqrt(np.mean(trk_truth ** 2)):.2f} mm")
    print(f"  tracking error, controller on EKF    {1000 * np.sqrt(np.mean(trk_ekf ** 2)):.2f} mm")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    for i, name in enumerate("xyz"):
        ax[i].plot(ekf["t"], ekf["x_des"][:, i], "k--", lw=1, label="desired")
        ax[i].plot(ekf["t"], ekf["x"][:, i], lw=1.5, label="true (flying on EKF)")
        ax[i].plot(ekf["t"], ekf["x_est"][:, i], lw=1, label="EKF estimate")
        ax[i].set_ylabel(f"{name} [m] (z down)")
    ax[0].legend(loc="upper right", fontsize=8)
    ax[-1].set_xlabel("t [s]")
    fig.suptitle("Team SE(3) controller flying on the Crazyflie EKF estimate")
    fig.tight_layout()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "se3_helix_on_estimate.png")
    fig.savefig(out, dpi=110)
    print(f"plot saved to {out}")


if __name__ == "__main__":
    main()
