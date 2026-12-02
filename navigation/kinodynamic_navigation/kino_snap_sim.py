#!/usr/bin/env python3
"""
Full 3-Layer Navigation & Control Simulation for Crazyflie 2.1 Brushless
==========================================================================
1. Kinodynamic A* Planner  (navigation/kinodynamic_planner.py)
2. Minimum-Snap Generator  (navigation/minimum_snap_planner/minimum_snap.py)
3. SE(3) Geometric Control (Lee et al., 2010 - Crazyflie 2.1 Brushless)

Full interactive editing: V-Cylinder, H-Plate, V-Box obstacles, Start/Goal, Speed & Safety Margin.
"""

import os
import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import TextBox, Button, Slider, RadioButtons
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from scipy.integrate import solve_ivp

CURR_DIR = os.path.dirname(os.path.abspath(__file__))
NAV_DIR = os.path.dirname(CURR_DIR)
sys.path.append(CURR_DIR)
sys.path.append(NAV_DIR)
sys.path.append(os.path.join(NAV_DIR, "minimum_snap_planner"))

from kinodynamic_planner import KinodynamicAStar, CylinderObstacle, BoxObstacle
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
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]], dtype=float)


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


def plot_obstacle(ax, obs):
    if isinstance(obs, CylinderObstacle):
        z = np.linspace(obs.z_min, obs.z_max, 12)
        theta = np.linspace(0, 2 * np.pi, 24)
        theta_grid, z_grid = np.meshgrid(theta, z)
        x_grid = obs.x + obs.radius * np.cos(theta_grid)
        y_grid = obs.y + obs.radius * np.sin(theta_grid)
        ax.plot_surface(x_grid, y_grid, z_grid, color="#ef4444", alpha=0.35, edgecolor="none")
    elif isinstance(obs, BoxObstacle):
        x0, y0, z0 = obs.min_pt
        x1, y1, z1 = obs.max_pt
        verts = [
            [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0]],
            [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
            [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
            [[x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1]],
            [[x0, y0, z0], [x0, y1, z0], [x0, y1, z1], [x0, y0, z1]],
            [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
        ]
        is_plate = obs.size[2] <= 0.15
        f_col = "#f97316" if is_plate else "#e11d48"
        poly = Poly3DCollection(verts, facecolors=f_col, linewidths=0.7, edgecolors="#fecdd3", alpha=0.38)
        ax.add_collection3d(poly)


def run_full_pipeline(start_enu: np.ndarray, goal_enu: np.ndarray, obstacles: list, v_avg: float, drone_rad: float):
    planner = KinodynamicAStar(obstacles, drone_radius=drone_rad, v_max=max(v_avg * 1.6, 0.8))
    wps_enu = planner.plan(start_enu, goal_enu)

    wps_ned = wps_enu.copy()
    wps_ned[:, 2] = -wps_enu[:, 2]
    dists = np.linalg.norm(np.diff(wps_ned, axis=0), axis=1)
    seg_times = np.maximum(dists / max(v_avg, 0.15), 0.45)
    if len(seg_times) >= 2:
        seg_times[0] *= 1.45
        seg_times[-1] *= 1.45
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
    t_end = traj.total_time + 0.6
    t_eval = np.linspace(0.0, t_end, 450)
    sol = solve_ivp(rhs, (0.0, t_end), y0, t_eval=t_eval, method="RK45", rtol=1e-6, atol=1e-8)

    xs_enu = sol.y[:3].T.copy()
    xs_enu[:, 2] = -xs_enu[:, 2]

    xds_enu = np.array([traj.evaluate(t)["xd"] for t in t_eval])
    xds_enu[:, 2] = -xds_enu[:, 2]

    pos_err = np.linalg.norm(xs_enu - xds_enu, axis=1)
    max_rotor = max(
        se3_control(sol.y[:3, k], sol.y[3:6, k], sol.y[6:15, k].reshape(3, 3), sol.y[15:18, k], traj.evaluate(t))[2].max()
        for k, t in enumerate(t_eval)
    )

    clearances = [o.distance_to_point(p) for p in xs_enu for o in obstacles]
    min_clearance = min(clearances) if clearances else np.inf
    return t_eval, xs_enu, xds_enu, wps_enu, pos_err, max_rotor, min_clearance


def main():
    plt.style.use("dark_background")

    def make_default_obs():
        return [
            CylinderObstacle(0.55, 0.45, 0.0, 1.4, 0.18),          # Vertical pillar
            BoxObstacle([1.0, 0.85, 0.65], [0.75, 0.75, 0.08]),     # Horizontal plate at z=0.65m
            BoxObstacle([1.45, 1.15, 0.55], [0.22, 0.65, 1.10]),    # Vertical wall/box
        ]

    presets = {
        "V-Cyl":   ("Cyl (x,y,z_max,r): ",   "0.9, 0.8, 1.4, 0.18"),
        "H-Plate": ("Plate (x,y,z,wx,wy): ", "1.0, 0.85, 0.75, 0.7, 0.7"),
        "V-Box":   ("Box (x,y,z,dx,dy,dz): ", "1.3, 0.6, 0.5, 0.25, 0.6, 1.0"),
    }

    state = {
        "start": np.array([0.0, 0.0, 0.4]),
        "goal": np.array([1.8, 1.5, 0.8]),
        "obs": make_default_obs(),
        "obs_type": "H-Plate",
        "v_avg": 0.55,
        "drone_rad": 0.12,
    }

    fig = plt.figure(figsize=(14, 7.8))
    fig.canvas.manager.set_window_title("Crazyflie 2.1 - Full 3D Obstacle & Kinodynamic Editor")
    plt.subplots_adjust(left=0.06, right=0.97, top=0.93, bottom=0.31, wspace=0.24)

    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    ax_err = fig.add_subplot(1, 2, 2)
    status_text = fig.text(0.06, 0.21, "", fontsize=9.0, family="monospace", color="#38bdf8")

    def refresh():
        try:
            t_eval, xs, xds, wps, pos_err, max_rotor, min_clear = run_full_pipeline(
                state["start"], state["goal"], state["obs"], state["v_avg"], state["drone_rad"]
            )
        except Exception as exc:
            status_text.set_text(f"[Planner Error]: {exc}")
            status_text.set_color("#f87171")
            fig.canvas.draw_idle()
            return

        status_text.set_color("#38bdf8")
        ax3d.cla()
        for obs in state["obs"]:
            plot_obstacle(ax3d, obs)

        ax3d.plot(xds[:, 0], xds[:, 1], xds[:, 2], "--", color="#f59e0b", lw=1.5, label="Minimum-Snap Ref")
        ax3d.plot(xs[:, 0], xs[:, 1], xs[:, 2], "-", color="#22d3ee", lw=2.2, label="Crazyflie Actual")
        ax3d.scatter(wps[:, 0], wps[:, 1], wps[:, 2], color="#a855f7", s=32, label="Kinodynamic WPs")
        ax3d.scatter(*state["start"], color="#10b981", s=80, marker="^", label="Start")
        ax3d.scatter(*state["goal"], color="#f43f5e", s=80, marker="*", label="Goal")

        ax3d.set_title("3D Obstacle Avoidance (Vertical & Horizontal)")
        ax3d.set_xlabel("X [m]")
        ax3d.set_ylabel("Y [m]")
        ax3d.set_zlabel("Z Altitude [m]")
        ax3d.set_xlim(-0.2, 2.2)
        ax3d.set_ylim(-0.2, 2.0)
        ax3d.set_zlim(0.0, 1.8)
        ax3d.legend(loc="upper left", fontsize=8.0)

        ax_err.cla()
        ax_err.plot(t_eval, pos_err * 1000.0, color="#34d399", lw=1.8, label="Tracking Error ||e_x|| [mm]")
        ax_err.set_title("SE(3) Tracking Error Over Time")
        ax_err.set_xlabel("Time [s]")
        ax_err.set_ylabel("Error [mm]")
        ax_err.grid(True, alpha=0.25)
        ax_err.legend(loc="upper right", fontsize=8.5)

        clear_str = f"{min_clear * 100:.1f} cm" if np.isfinite(min_clear) else "N/A"
        status_text.set_text(
            f"[Environment]: {len(state['obs'])} Obstacles | {len(wps)} Waypoints | Min Clearance = {clear_str}\n"
            f"[Metrics]:     Max Tracking Error = {pos_err.max()*1000:.2f} mm | "
            f"Max Rotor Thrust = {max_rotor:.3f} / {F_ROTOR_MAX:.3f} N"
        )
        fig.canvas.draw_idle()

    # --- Bottom Control Panel ---
    # Row 1: Obstacle Type Selector + Obstacle Params + Obstacle Buttons
    ax_radio = plt.axes([0.06, 0.08, 0.11, 0.11], facecolor="#1e293b")
    radio_type = RadioButtons(ax_radio, ("V-Cyl", "H-Plate", "V-Box"), active=1, activecolor="#38bdf8")
    for lbl in radio_type.labels:
        lbl.set_color("#e2e8f0")
        lbl.set_fontsize(8.5)

    ax_obs = plt.axes([0.31, 0.145, 0.24, 0.042])
    tb_obs = TextBox(ax_obs, presets["H-Plate"][0], initial=presets["H-Plate"][1], color="#1e293b", hovercolor="#334155")
    tb_obs.label.set_color("#e2e8f0")
    tb_obs.label.set_fontsize(8.5)

    ax_add_obs = plt.axes([0.57, 0.145, 0.09, 0.042])
    btn_add_obs = Button(ax_add_obs, "Add Obs", color="#0284c7", hovercolor="#0369a1")

    ax_del_obs = plt.axes([0.67, 0.145, 0.09, 0.042])
    btn_del_obs = Button(ax_del_obs, "Del Last", color="#be123c", hovercolor="#9f1239")

    ax_clr_obs = plt.axes([0.77, 0.145, 0.09, 0.042])
    btn_clr_obs = Button(ax_clr_obs, "Clear Obs", color="#7f1d1d", hovercolor="#991b1b")

    # Row 2: Start / Goal Inputs + Run / Reset
    ax_start = plt.axes([0.27, 0.085, 0.15, 0.042])
    tb_start = TextBox(ax_start, "Start (x,y,z): ", initial="0.0, 0.0, 0.4", color="#1e293b", hovercolor="#334155")
    tb_start.label.set_color("#e2e8f0")
    tb_start.label.set_fontsize(8.5)

    ax_goal = plt.axes([0.52, 0.085, 0.15, 0.042])
    tb_goal = TextBox(ax_goal, "Goal (x,y,z): ", initial="1.8, 1.5, 0.8", color="#1e293b", hovercolor="#334155")
    tb_goal.label.set_color("#e2e8f0")
    tb_goal.label.set_fontsize(8.5)

    ax_run = plt.axes([0.70, 0.085, 0.08, 0.042])
    btn_run = Button(ax_run, "Run", color="#059669", hovercolor="#047857")

    ax_rst = plt.axes([0.79, 0.085, 0.08, 0.042])
    btn_rst = Button(ax_rst, "Reset", color="#475569", hovercolor="#334155")

    # Row 3: Live Tuning Sliders
    ax_spd = plt.axes([0.16, 0.035, 0.30, 0.025])
    sld_spd = Slider(ax_spd, "Avg Speed [m/s] ", 0.25, 1.20, valinit=0.55, valstep=0.05, color="#38bdf8")

    ax_rad = plt.axes([0.60, 0.035, 0.27, 0.025])
    sld_rad = Slider(ax_rad, "Safety Margin [m] ", 0.08, 0.25, valinit=0.12, valstep=0.01, color="#a855f7")

    def on_type_change(label):
        state["obs_type"] = label
        lbl_txt, init_val = presets[label]
        tb_obs.label.set_text(lbl_txt)
        tb_obs.set_val(init_val)
        fig.canvas.draw_idle()

    def add_obs_action(_=None):
        try:
            vals = [float(v.strip()) for v in tb_obs.text.split(",")]
            kind = state["obs_type"]
            if kind == "V-Cyl" and len(vals) == 4 and vals[3] > 0.02:
                state["obs"].append(CylinderObstacle(vals[0], vals[1], 0.0, vals[2], vals[3]))
                refresh()
            elif kind == "H-Plate" and len(vals) == 5:
                state["obs"].append(BoxObstacle([vals[0], vals[1], vals[2]], [vals[3], vals[4], 0.08]))
                refresh()
            elif kind == "V-Box" and len(vals) == 6:
                state["obs"].append(BoxObstacle([vals[0], vals[1], vals[2]], [vals[3], vals[4], vals[5]]))
                refresh()
        except ValueError:
            pass

    def del_obs_action(_):
        if state["obs"]:
            state["obs"].pop()
            refresh()

    def clear_obs_action(_):
        state["obs"] = []
        refresh()

    def apply_endpoints(_=None):
        try:
            s_vals = [float(v.strip()) for v in tb_start.text.split(",")]
            g_vals = [float(v.strip()) for v in tb_goal.text.split(",")]
            if len(s_vals) == 3 and len(g_vals) == 3:
                state["start"] = np.array(s_vals)
                state["goal"] = np.array(g_vals)
                refresh()
        except ValueError:
            pass

    def reset_action(_):
        state["start"] = np.array([0.0, 0.0, 0.4])
        state["goal"] = np.array([1.8, 1.5, 0.8])
        state["obs"] = make_default_obs()
        state["v_avg"] = 0.55
        state["drone_rad"] = 0.12
        tb_start.set_val("0.0, 0.0, 0.4")
        tb_goal.set_val("1.8, 1.5, 0.8")
        sld_spd.eventson = False
        sld_spd.reset()
        sld_spd.eventson = True
        sld_rad.eventson = False
        sld_rad.reset()
        sld_rad.eventson = True
        refresh()

    radio_type.on_clicked(on_type_change)
    tb_obs.on_submit(add_obs_action)
    btn_add_obs.on_clicked(add_obs_action)
    btn_del_obs.on_clicked(del_obs_action)
    btn_clr_obs.on_clicked(clear_obs_action)
    tb_start.on_submit(apply_endpoints)
    tb_goal.on_submit(apply_endpoints)
    btn_run.on_clicked(apply_endpoints)
    btn_rst.on_clicked(reset_action)
    sld_spd.on_changed(lambda v: (state.update({"v_avg": float(v)}), refresh()))
    sld_rad.on_changed(lambda v: (state.update({"drone_rad": float(v)}), refresh()))

    refresh()
    plt.show()


if __name__ == "__main__":
    main()