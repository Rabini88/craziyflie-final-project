"""
Example: a PyBullet Crazyflie flying on the Crazyflie EKF estimate instead of PyBullet's truth.

Same set-up as the team's PyBullet sim (navigation/kinodynamic_navigation_ruti/navigation_sim):
a 39 g box, total thrust and body torques applied directly at 500 Hz, state read from PyBullet.
The only difference is the three lines marked  # <- EKF : PyBullet's true state goes into the
estimator, and the controller gets the estimate.

Run from the repo root (needs `pip install pybullet`):
    python -m estimation.examples.pybullet_on_estimate           # headless, prints errors, saves a plot
    python -m estimation.examples.pybullet_on_estimate --gui     # watch it in the PyBullet window
Flight: sit 0.5 s, take off to 1 m, fly a 1 m square, hover. Frame: z-up (PyBullet).
"""
import argparse
import os
import time

import numpy as np
import pybullet as p
import pybullet_data

from estimation.crazyflie_ekf import SimEstimator

M_CF, G = 0.039, 9.81
J_CF = np.diag([2.0e-5, 2.0e-5, 3.8e-5])
DT = 0.002                                     # 500 Hz physics + control
KX, KV, KR, KW = 0.79, 0.30, 9.7e-3, 7.5e-4  # Lee gains used in the team's Crazyflie sims


def reference(t):
    """Desired position [m], z-up: takeoff, 1 m square (4 s per side), hover."""
    corners = np.array([[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1], [0, 0, 1]], float)
    if t < 0.5:
        return np.zeros(3)
    if t < 2.5:
        return np.array([0, 0, (t - 0.5) / 2.0])
    s = (t - 2.5) / 4.0
    i = int(min(s, 3.999))
    if s >= 4:
        return corners[-1]
    a = s - i
    a = a * a * (3 - 2 * a)                    # smooth start/stop on each side
    return corners[i] + a * (corners[i + 1] - corners[i])


def lee_zup(x, v, R, W, xd):
    """Lee 2010 geometric controller, z-up form, zero desired velocity/acceleration feed-forward."""
    Fd = -KX * (x - xd) - KV * v + M_CF * G * np.array([0, 0, 1.0])
    f = float(Fd @ R[:, 2])
    b3 = Fd / np.linalg.norm(Fd)
    b2 = np.cross(b3, [1.0, 0, 0]); b2 /= np.linalg.norm(b2)
    Rd = np.column_stack((np.cross(b2, b3), b2, b3))
    S = Rd.T @ R - R.T @ Rd
    eR = 0.5 * np.array([S[2, 1], S[0, 2], S[1, 0]])
    M = -KR * eR - KW * W + np.cross(W, J_CF @ W)
    return max(f, 0.0), M


def run(gui=False, t_end=20.0, use_estimate=True):
    cid = p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -G)
    p.setTimeStep(DT)
    p.loadURDF("plane.urdf")
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.045, 0.045, 0.015])
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.045, 0.045, 0.015], rgbaColor=[0.1, 0.3, 0.95, 1])
    drone = p.createMultiBody(baseMass=M_CF, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis,
                              basePosition=[0, 0, 0.015], baseOrientation=[0, 0, 0, 1])
    p.changeDynamics(drone, -1, localInertiaDiagonal=list(np.diag(J_CF)), linearDamping=0.0, angularDamping=0.0)

    est = SimEstimator(frame="zup", mocap_mode="extpose", seed=1)             # <- EKF
    log = {k: [] for k in ("t", "x", "x_est", "xd")}
    for k in range(int(t_end / DT)):
        t = k * DT
        pos, orn = p.getBasePositionAndOrientation(drone)
        lin, ang = p.getBaseVelocity(drone)
        x, v = np.array(pos), np.array(lin)
        R = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
        W = R.T @ np.array(ang)
        flying = t >= 0.5
        e = est.update(t, x, v, R, W, is_flying=flying)                         # <- EKF
        xd = reference(t)
        if flying:
            if use_estimate:
                f, M = lee_zup(e.x, e.v, e.R, e.Omega, xd)                      # <- EKF
            else:
                f, M = lee_zup(x, v, R, W, xd)
            p.applyExternalForce(drone, -1, [0, 0, f], [0, 0, 0], p.LINK_FRAME)
            p.applyExternalTorque(drone, -1, M.tolist(), p.LINK_FRAME)
        p.stepSimulation()
        log["t"].append(t); log["x"].append(x); log["x_est"].append(e.x); log["xd"].append(xd)
        if gui:
            time.sleep(DT)
    p.disconnect(cid)
    return {k: np.array(v) for k, v in log.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--truth", action="store_true", help="fly on PyBullet truth instead (for comparison)")
    args = ap.parse_args()
    L = run(gui=args.gui, use_estimate=not args.truth)
    after = L["t"] >= 3.0
    est_err = np.linalg.norm(L["x_est"] - L["x"], axis=1)[after]
    trk = np.linalg.norm(L["x"] - L["xd"], axis=1)[after]
    print(f"flying on {'truth' if args.truth else 'the EKF estimate'}, t >= 3 s")
    print(f"  estimate error RMS  {1000 * np.sqrt(np.mean(est_err ** 2)):.2f} mm")
    print(f"  tracking error RMS  {1000 * np.sqrt(np.mean(trk ** 2)):.2f} mm")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
    ax[0].plot(L["xd"][:, 0], L["xd"][:, 1], "k--", label="desired")
    ax[0].plot(L["x"][:, 0], L["x"][:, 1], label="PyBullet truth")
    ax[0].plot(L["x_est"][:, 0], L["x_est"][:, 1], lw=1, label="EKF estimate")
    ax[0].set_aspect("equal"); ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]"); ax[0].legend(fontsize=8)
    ax[1].plot(L["t"], 1000 * np.linalg.norm(L["x_est"] - L["x"], axis=1))
    ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("|estimate - truth| [mm]"); ax[1].set_ylim(0, 20)
    fig.suptitle("PyBullet Crazyflie flying on the Crazyflie EKF")
    fig.tight_layout()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pybullet_on_estimate.png")
    fig.savefig(out, dpi=110)
    print(f"plot saved to {out}")


if __name__ == "__main__":
    main()
