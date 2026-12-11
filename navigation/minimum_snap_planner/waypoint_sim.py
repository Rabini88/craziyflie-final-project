#!/usr/bin/env python3
"""
Interactive Minimum-Snap + SE(3) Simulation for Crazyflie 2.1 Brushless
=========================================================================
- Imports MinimumSnapTrajectory from minimum_snap.py
- Uses the baseline Lee et al. (2010) SE(3) geometric controller
- Live controls: Add/Remove waypoints, Run, Reset, and adjust speed
"""

import os
import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import TextBox, Button, Slider
from scipy.integrate import solve_ivp

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from minimum_snap import MinimumSnapTrajectory


# --- Crazyflie 2.1 Brushless Parameters & Calibrated Gains ---
M_CF = 0.039
G = 9.81
D_ARM = 0.050
C_TF = 0.008
F_ROTOR_MAX = 0.225
J_CF = np.diag([2.0e-5, 2.0e-5, 3.8e-5])

KX = np.array([0.79, 0.79, 0.79])
KV = np.array([0.30, 0.30, 0.30])
KR = np.array([9.68e-3, 9.68e-3, 7.45e-3])
KOMEGA = np.array([7.48e-4, 7.48e-4, 9.04e-4])

D_XY = D_ARM / np.sqrt(2.0)
MIXER = np.array([
    [1.0,   1.0,   1.0,   1.0],
    [-D_XY, -D_XY, D_XY,  D_XY],
    [D_XY,  -D_XY, -D_XY, D_XY],
    [C_TF,  -C_TF, C_TF,  -C_TF],
], dtype=float)
INV_MIXER = np.linalg.inv(MIXER)
E3 = np.array([0.0, 0.0, 1.0])


def hat(v: np.ndarray) -> np.ndarray:
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ], dtype=float)


def vee(S: np.ndarray) -> np.ndarray:
    return np.array([S[2, 1], S[0, 2], S[1, 0]], dtype=float)


def unit_vec_derivs(u: np.ndarray, u_dot: np.ndarray, u_ddot: np.ndarray):
    nu = np.linalg.norm(u)
    n = u / nu
    nd = u_dot / nu - (np.dot(u, u_dot) / (nu ** 3)) * u
    ndd = (
        u_ddot / nu
        - 2.0 * (np.dot(u, u_dot) / (nu ** 3)) * u_dot
        - ((np.dot(u_dot, u_dot) + np.dot(u, u_ddot)) / (nu ** 3)
           - 3.0 * (np.dot(u, u_dot) ** 2) / (nu ** 5)) * u
    )
    return n, nd, ndd


def se3_control(x: np.ndarray, v: np.ndarray, R: np.ndarray, Omega: np.ndarray, ref: dict):
    """Baseline SE(3) geometric tracking controller (Lee et al., 2010)."""
    ex = x - ref["xd"]
    ev = v - ref["vd"]

    A_vec = -KX * ex - KV * ev - M_CF * G * E3 + M_CF * ref["ad"]
    b3 = R @ E3
    f = -np.dot(A_vec, b3)

    a_vec = G * E3 - (f / M_CF) * b3
    ea = a_vec - ref["ad"]
    A_dot = -KX * ev - KV * ea + M_CF * ref["jd"]

    b3d, b3d_dot, _ = unit_vec_derivs(-A_vec, -A_dot, np.zeros(3))
    C_vec = np.cross(b3d, ref["b1d"])
    C_dot = np.cross(b3d_dot, ref["b1d"]) + np.cross(b3d, ref["b1d_dot"])
    b2d, b2d_dot, _ = unit_vec_derivs(C_vec, C_dot, np.zeros(3))
    b1d_p = np.cross(b2d, b3d)
    b1d_pd = np.cross(b2d_dot, b3d) + np.cross(b2d, b3d_dot)

    Rd = np.column_stack((b1d_p, b2d, b3d))
    Rd_dot = np.column_stack((b1d_pd, b2d_dot, b3d_dot))

    f_dot = -np.dot(A_dot, b3) - np.dot(A_vec, R @ hat(Omega) @ E3)
    j_vec = -(f_dot / M_CF) * b3 - (f / M_CF) * (R @ hat(Omega) @ E3)
    ej = j_vec - ref["jd"]
    A_ddot = -KX * ea - KV * ej + M_CF * ref["sd"]

    _, _, b3d_ddot = unit_vec_derivs(-A_vec, -A_dot, -A_ddot)
    C_ddot = (
        np.cross(b3d_ddot, ref["b1d"])
        + 2.0 * np.cross(b3d_dot, ref["b1d_dot"])
        + np.cross(b3d, ref["b1d_ddot"])
    )
    _, _, b2d_ddot = unit_vec_derivs(C_vec, C_dot, C_ddot)
    b1d_pdd = (
        np.cross(b2d_ddot, b3d)
        + 2.0 * np.cross(b2d_dot, b3d_dot)
        + np.cross(b2d, b3d_ddot)
    )
    Rd_ddot = np.column_stack((b1d_pdd, b2d_ddot, b3d_ddot))

    Omega_d = vee(Rd.T @ Rd_dot)
    Omega_d_dot = vee(Rd.T @ Rd_ddot - hat(Omega_d) @ hat(Omega_d))

    eR = 0.5 * vee(Rd.T @ R - R.T @ Rd)
    eOmega = Omega - R.T @ Rd @ Omega_d

    M = (
        -KR * eR
        - KOMEGA * eOmega
        + np.cross(Omega, J_CF @ Omega)
        - J_CF @ (hat(Omega) @ R.T @ Rd @ Omega_d - R.T @ Rd @ Omega_d_dot)
    )

    rotors = np.clip(INV_MIXER @ np.array([f, M[0], M[1], M[2]]), 0.0, F_ROTOR_MAX)
    u_sat = MIXER @ rotors
    return u_sat[0], u_sat[1:4], rotors


def simulate_mission(waypoints_enu: np.ndarray, v_avg: float = 0.5):
    """Converts ENU waypoints (z=altitude) to NED, plans Minimum-Snap, and integrates."""
    wps_ned = waypoints_enu.copy()
    wps_ned[:, 2] = -waypoints_enu[:, 2]

    dists = np.linalg.norm(np.diff(wps_ned, axis=0), axis=1)
    seg_times = np.maximum(dists / max(v_avg, 0.1), 0.7)
    traj = MinimumSnapTrajectory(wps_ned, seg_times)

    def rhs(t, y):
        x, v, R, O = y[:3], y[3:6], y[6:15].reshape(3, 3), y[15:18]
        f, M, _ = se3_control(x, v, R, O, traj.evaluate(t))
        return np.concatenate([
            v,
            G * E3 - (f / M_CF) * (R @ E3),
            (R @ hat(O)).reshape(-1),
            np.linalg.solve(J_CF, M - np.cross(O, J_CF @ O)),
        ])

    y0 = np.concatenate([wps_ned[0], np.zeros(3), np.eye(3).reshape(-1), np.zeros(3)])
    t_end = traj.total_time + 0.8
    t_eval = np.linspace(0.0, t_end, 450)
    sol = solve_ivp(rhs, (0.0, t_end), y0, t_eval=t_eval, method="RK45", rtol=1e-6, atol=1e-8)

    xs_enu = sol.y[:3].T.copy()
    xs_enu[:, 2] = -xs_enu[:, 2]

    xds_ned = np.array([traj.evaluate(t)["xd"] for t in t_eval])
    xds_enu = xds_ned.copy()
    xds_enu[:, 2] = -xds_enu[:, 2]

    pos_err = np.linalg.norm(xs_enu - xds_enu, axis=1)
    max_rotor = max(
        se3_control(sol.y[:3, k], sol.y[3:6, k], sol.y[6:15, k].reshape(3, 3), sol.y[15:18, k], traj.evaluate(t))[2].max()
        for k, t in enumerate(t_eval)
    )
    return t_eval, xs_enu, xds_enu, pos_err, max_rotor


def main():
    plt.style.use("dark_background")

    default_wps = [
        [0.0, 0.0, 0.0],
        [0.6, 0.0, 0.5],
        [0.6, 0.8, 0.8],
        [0.0, 0.8, 0.5],
    ]
    state = {"wps": [list(p) for p in default_wps], "v_avg": 0.5}

    fig = plt.figure(figsize=(13, 7))
    fig.canvas.manager.set_window_title("Crazyflie 2.1 - Minimum-Snap & SE(3) Planner")
    plt.subplots_adjust(left=0.06, right=0.97, top=0.92, bottom=0.25, wspace=0.25)

    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    ax_err = fig.add_subplot(1, 2, 2)
    status_text = fig.text(0.06, 0.15, "", fontsize=9.0, family="monospace", color="#38bdf8")

    def refresh():
        wps_arr = np.array(state["wps"], dtype=float)
        t_eval, xs, xds, pos_err, max_rotor = simulate_mission(wps_arr, state["v_avg"])

        ax3d.cla()
        ax3d.plot(xds[:, 0], xds[:, 1], xds[:, 2], "--", color="#f59e0b", lw=1.6, label="Minimum-Snap Ref")
        ax3d.plot(xs[:, 0], xs[:, 1], xs[:, 2], "-", color="#22d3ee", lw=2.0, label="Crazyflie Actual")
        ax3d.scatter(wps_arr[:, 0], wps_arr[:, 1], wps_arr[:, 2], color="#f43f5e", s=55, zorder=5, label="Waypoints")
        for idx, wp in enumerate(wps_arr):
            ax3d.text(wp[0], wp[1], wp[2] + 0.03, f"WP{idx}", color="#e2e8f0", fontsize=8.5)

        ax3d.set_title("3D Flight Path (ENU Altitude [m])")
        ax3d.set_xlabel("X [m]")
        ax3d.set_ylabel("Y [m]")
        ax3d.set_zlabel("Z Altitude [m]")
        ax3d.legend(loc="upper left", fontsize=8.5)

        ax_err.cla()
        ax_err.plot(t_eval, pos_err * 1000.0, color="#34d399", lw=1.8, label="Position Error ||e_x|| [mm]")
        ax_err.set_title("Tracking Error Over Time")
        ax_err.set_xlabel("Time [s]")
        ax_err.set_ylabel("Error [mm]")
        ax_err.grid(True, alpha=0.25)
        ax_err.legend(loc="upper right", fontsize=8.5)

        if len(wps_arr) <= 5:
            wp_str = " -> ".join([f"({p[0]:.1f},{p[1]:.1f},{p[2]:.1f})" for p in wps_arr])
        else:
            head = " -> ".join([f"({p[0]:.1f},{p[1]:.1f},{p[2]:.1f})" for p in wps_arr[:3]])
            tail = f"({wps_arr[-1][0]:.1f},{wps_arr[-1][1]:.1f},{wps_arr[-1][2]:.1f})"
            wp_str = f"{head} -> ... -> {tail}"

        status_text.set_text(
            f"[Waypoints ({len(wps_arr)})]: {wp_str}\n"
            f"[Metrics]: Max Error = {pos_err.max()*1000:.2f} mm | "
            f"Max Rotor Thrust = {max_rotor:.3f} / {F_ROTOR_MAX:.3f} N"
        )
        fig.canvas.draw_idle()

    # --- Interactive Widgets (Bottom Panel: Separate Run & Reset) ---
    ax_box = plt.axes([0.15, 0.08, 0.18, 0.045])
    tb_wp = TextBox(ax_box, "Add WP (x,y,z): ", initial="0.0, 0.0, 0.2", color="#1e293b", hovercolor="#334155")
    tb_wp.label.set_color("#e2e8f0")

    ax_add = plt.axes([0.35, 0.08, 0.09, 0.045])
    btn_add = Button(ax_add, "Add WP", color="#0284c7", hovercolor="#0369a1")

    ax_del = plt.axes([0.46, 0.08, 0.11, 0.045])
    btn_del = Button(ax_del, "Remove Last", color="#be123c", hovercolor="#9f1239")

    ax_run = plt.axes([0.59, 0.08, 0.09, 0.045])
    btn_run = Button(ax_run, "Run", color="#059669", hovercolor="#047857")

    ax_rst = plt.axes([0.70, 0.08, 0.09, 0.045])
    btn_rst = Button(ax_rst, "Reset", color="#475569", hovercolor="#334155")

    ax_spd = plt.axes([0.15, 0.02, 0.64, 0.03])
    sld_spd = Slider(ax_spd, "Avg Speed [m/s] ", 0.2, 1.5, valinit=0.5, valstep=0.05, color="#38bdf8")

    def add_wp_action(_=None):
        try:
            parts = [float(v.strip()) for v in tb_wp.text.split(",")]
            if len(parts) == 3 and not np.allclose(parts, state["wps"][-1]):
                state["wps"].append(parts)
                refresh()
        except ValueError:
            pass

    def remove_wp_action(_):
        if len(state["wps"]) > 2:
            state["wps"].pop()
            refresh()

    def run_action(_):
        refresh()

    def reset_action(_):
        state["wps"] = [list(p) for p in default_wps]
        state["v_avg"] = 0.5
        sld_spd.eventson = False
        sld_spd.reset()
        sld_spd.eventson = True
        refresh()

    def speed_action(val):
        state["v_avg"] = float(val)
        refresh()

    tb_wp.on_submit(add_wp_action)
    btn_add.on_clicked(add_wp_action)
    btn_del.on_clicked(remove_wp_action)
    btn_run.on_clicked(run_action)
    btn_rst.on_clicked(reset_action)
    sld_spd.on_changed(speed_action)

    refresh()
    plt.show()


if __name__ == "__main__":
    main()