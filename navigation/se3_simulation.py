#!/usr/bin/env python3
"""
Geometric tracking control of a quadrotor UAV on SE(3)
======================================================
Implements the controller of

    T. Lee, M. Leok, N. H. McClamroch,
    "Geometric Tracking Control of a Quadrotor UAV on SE(3)", CDC 2010,

and reproduces Case I of the paper (elliptical helix with rotating heading).

Conventions (identical to the paper)
------------------------------------
* Inertial frame:  e3 points DOWN (gravity acts along +e3).
* Body frame:      b3 points DOWN, thrust acts along -b3.
* R in SO(3) maps body -> inertial,  R_dot = R * hat(Omega).
* Equations of motion (paper eq. 2-5):
      x_dot = v
      m v_dot = m g e3 - f R e3
      R_dot = R hat(Omega)
      J Omega_dot + Omega x J Omega = M

Structure
---------
* QuadrotorParams / ControllerGains   : plain parameter containers
* Trajectory / HelixTrajectory        : reference generator (analytic derivatives
                                        up to snap + heading derivatives)
                                        -> swap this for a navigation planner
* GeometricController                 : (t, x, v, R, Omega) -> (f, M)
* QuadrotorDynamics                   : rigid-body model + closed-loop integration
* main()                              : Case I, 0..10 s, saves 3D plot +
                                        convergence plot to ./results/
"""

import argparse
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

E3 = np.array([0.0, 0.0, 1.0])


# =============================================================================
# Lie-group and differentiation helpers
# =============================================================================
def hat(v):
    """hat map R^3 -> so(3):  hat(x) y = x cross y."""
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def vee(S):
    """vee map so(3) -> R^3 (inverse of hat)."""
    return np.array([S[2, 1], S[0, 2], S[1, 0]])


def project_SO3(R):
    """Nearest rotation matrix (Frobenius norm) via SVD; det is forced to +1."""
    U, _, Vt = np.linalg.svd(R)
    D = np.diag([1.0, 1.0, np.linalg.det(U @ Vt)])
    return U @ D @ Vt


def unit_with_derivatives(q, dq, ddq):
    """Return u = q/|q| together with du/dt and d2u/dt2 (exact, analytic)."""
    n = np.linalg.norm(q)
    u = q / n
    s = u @ dq                      # d|q|/dt
    p = dq - u * s
    du = p / n
    dp = ddq - du * s - u * (du @ dq + u @ ddq)
    ddu = dp / n - p * s / n**2
    return u, du, ddu


def cross_with_derivatives(a, da, dda, b, db, ddb):
    """Return c = a x b with its first and second time derivatives."""
    c = np.cross(a, b)
    dc = np.cross(da, b) + np.cross(a, db)
    ddc = np.cross(dda, b) + 2.0 * np.cross(da, db) + np.cross(a, ddb)
    return c, dc, ddc


def attitude_error_function(R, Rd):
    """Psi(R, Rd) = 0.5 tr(I - Rd^T R)   (paper eq. 8)."""
    return 0.5 * np.trace(np.eye(3) - Rd.T @ R)


# =============================================================================
# Parameters
# =============================================================================
@dataclass(frozen=True)
class QuadrotorParams:
    m: float = 4.34                                    # mass [kg]
    J: np.ndarray = field(                             # inertia [kg m^2]
        default_factory=lambda: np.diag([0.0820, 0.0845, 0.1377]))
    d: float = 0.315                                   # arm length [m]
    c_tau_f: float = 8.004e-4                          # torque/thrust ratio [m]
    g: float = 9.81                                    # gravity [m/s^2]

    def allocation_matrix(self):
        """Matrix of paper eq. (1):  [f, M1, M2, M3]^T = A_mix [f1..f4]^T."""
        d, c = self.d, self.c_tau_f
        return np.array([[1.0, 1.0, 1.0, 1.0],
                         [0.0, -d, 0.0, d],
                         [d, 0.0, -d, 0.0],
                         [-c, c, -c, c]])

    def rotor_thrusts(self, f, M):
        """Individual rotor thrusts f1..f4 for a given (f, M) (inverts eq. 1)."""
        return np.linalg.solve(self.allocation_matrix(), np.concatenate(([f], M)))


@dataclass(frozen=True)
class ControllerGains:
    kx: float
    kv: float
    kR: float
    kOmega: float

    @classmethod
    def paper_case_1(cls, m):
        return cls(kx=16.0 * m, kv=5.6 * m, kR=8.81, kOmega=2.54)


# =============================================================================
# Reference trajectories
# =============================================================================
@dataclass
class DesiredState:
    """Everything the controller needs from the planner at time t."""
    x: np.ndarray       # position
    v: np.ndarray       # velocity
    a: np.ndarray       # acceleration
    j: np.ndarray       # jerk
    s: np.ndarray       # snap
    b1: np.ndarray      # desired heading direction b1d
    db1: np.ndarray     # d/dt b1d
    ddb1: np.ndarray    # d2/dt2 b1d


class Trajectory:
    """Interface: a navigation/planning module only has to implement __call__."""

    def __call__(self, t) -> DesiredState:
        raise NotImplementedError


class HelixTrajectory(Trajectory):
    """Case I of the paper: elliptical helix with a heading rotating at pi rad/s."""

    def __call__(self, t):
        w = np.pi
        c, s = np.cos(w * t), np.sin(w * t)
        return DesiredState(
            x=np.array([0.4 * t, 0.4 * s, 0.6 * c]),
            v=np.array([0.4, 0.4 * w * c, -0.6 * w * s]),
            a=np.array([0.0, -0.4 * w**2 * s, -0.6 * w**2 * c]),
            j=np.array([0.0, -0.4 * w**3 * c, 0.6 * w**3 * s]),
            s=np.array([0.0, 0.4 * w**4 * s, 0.6 * w**4 * c]),
            b1=np.array([c, s, 0.0]),
            db1=w * np.array([-s, c, 0.0]),
            ddb1=-w**2 * np.array([c, s, 0.0]),
        )


# =============================================================================
# Geometric controller
# =============================================================================
class GeometricController:
    """
    SE(3) geometric tracking controller (paper eq. 12, 15, 16).

    compute(t, x, v, R, Omega) -> (f, M)

    Omega_d and dOmega_d are obtained analytically (no finite differences):
    differentiating  A -> b3d -> b2d -> b1d -> Rd  needs dA and d2A, which follow
    exactly from the trajectory jerk/snap, the closed-loop acceleration
    a = g e3 - (f/m) R e3, and  f_dot = -(dA . R e3 + A . R hat(Omega) e3).
    """

    def __init__(self, params, gains, trajectory):
        self.p = params
        self.k = gains
        self.traj = trajectory

    def compute(self, t, x, v, R, Omega, return_info=False):
        p, k = self.p, self.k
        des = self.traj(t)

        # ---- translational part (eq. 6, 7, 12, 15) --------------------------
        ex = x - des.x
        ev = v - des.v
        A = -k.kx * ex - k.kv * ev - p.m * p.g * E3 + p.m * des.a
        b3 = R @ E3
        f = -A @ b3                                    # eq. (15)

        # ---- exact time derivatives of A -------------------------------------
        a_cl = p.g * E3 - (f / p.m) * b3               # closed-loop acceleration
        eaa = a_cl - des.a                             # d(ev)/dt
        dA = -k.kx * ev - k.kv * eaa + p.m * des.j
        db3 = R @ hat(Omega) @ E3                      # d(R e3)/dt
        df = -(dA @ b3 + A @ db3)
        da_cl = -(df / p.m) * b3 - (f / p.m) * db3
        ddA = -k.kx * eaa - k.kv * (da_cl - des.j) + p.m * des.s

        # ---- desired attitude and its derivatives ----------------------------
        b3d, db3d, ddb3d = (-q for q in unit_with_derivatives(A, dA, ddA))
        c, dc, ddc = cross_with_derivatives(b3d, db3d, ddb3d,
                                            des.b1, des.db1, des.ddb1)
        b2d, db2d, ddb2d = unit_with_derivatives(c, dc, ddc)
        b1d, db1d, ddb1d = cross_with_derivatives(b2d, db2d, ddb2d,
                                                  b3d, db3d, ddb3d)

        Rd = np.column_stack((b1d, b2d, b3d))          # [b2d x b3d, b2d, b3d]
        Rd_dot = np.column_stack((db1d, db2d, db3d))
        Rd_ddot = np.column_stack((ddb1d, ddb2d, ddb3d))

        Omega_d = vee(Rd.T @ Rd_dot)
        X = Rd.T @ Rd_ddot + Rd_dot.T @ Rd_dot         # = hat(dOmega_d) (skew)
        dOmega_d = vee(0.5 * (X - X.T))

        # ---- attitude errors (eq. 10, 11) and moment (eq. 16) ----------------
        eR = 0.5 * vee(Rd.T @ R - R.T @ Rd)
        RtRd = R.T @ Rd
        eOmega = Omega - RtRd @ Omega_d

        M = (-k.kR * eR - k.kOmega * eOmega
             + np.cross(Omega, p.J @ Omega)
             - p.J @ (hat(Omega) @ RtRd @ Omega_d - RtRd @ dOmega_d))

        if return_info:
            return f, M, {"ex": ex, "ev": ev, "eR": eR, "eOmega": eOmega,
                          "Rd": Rd, "Psi": attitude_error_function(R, Rd)}
        return f, M


# =============================================================================
# Rigid-body dynamics + closed-loop integration
# =============================================================================
class QuadrotorDynamics:
    """State vector y = [x(3), v(3), vec(R)(9, row-major), Omega(3)]  (18 states)."""

    def __init__(self, params):
        self.p = params
        self.J_inv = np.linalg.inv(params.J)

    @staticmethod
    def pack(x, v, R, Omega):
        return np.concatenate((x, v, R.ravel(), Omega))

    @staticmethod
    def unpack(y):
        return y[0:3], y[3:6], y[6:15].reshape(3, 3), y[15:18]

    def derivatives(self, y, f, M):
        """Paper eq. (2)-(5)."""
        p = self.p
        _, v, R, Omega = self.unpack(y)
        x_dot = v
        v_dot = p.g * E3 - (f / p.m) * (R @ E3)
        R_dot = R @ hat(Omega)
        Omega_dot = self.J_inv @ (M - np.cross(Omega, p.J @ Omega))
        return np.concatenate((x_dot, v_dot, R_dot.ravel(), Omega_dot))

    def closed_loop_rhs(self, t, y, controller):
        x, v, R, Omega = self.unpack(y)
        R = project_SO3(R)                    # controller always sees a valid R
        f, M = controller.compute(t, x, v, R, Omega)
        y_proj = self.pack(x, v, R, Omega)
        return self.derivatives(y_proj, f, M)

    def simulate(self, controller, y0, t_final, dt_out=0.01, rtol=1e-8, atol=1e-8):
        """
        Integrate with RK45 in short segments of length dt_out.  After every
        segment R is re-projected onto SO(3) with an SVD, so the *stored* state
        (not only the one seen by the controller) cannot drift off the manifold.
        """
        n = int(round(t_final / dt_out))
        t = np.linspace(0.0, t_final, n + 1)
        Y = np.empty((n + 1, y0.size))
        Y[0] = y0
        y = y0.copy()
        for i in range(n):
            sol = solve_ivp(self.closed_loop_rhs, (t[i], t[i + 1]), y,
                            args=(controller,), method="RK45",
                            rtol=rtol, atol=atol, max_step=dt_out)
            if not sol.success:
                raise RuntimeError(f"Integration failed at t={t[i]:.3f}: {sol.message}")
            y = sol.y[:, -1].copy()
            y[6:15] = project_SO3(y[6:15].reshape(3, 3)).ravel()
            Y[i + 1] = y
        return t, Y


# =============================================================================
# Plotting
# =============================================================================
def plot_trajectory_3d(x_des, x_act):
    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(*x_des, "r--", lw=1.8, label="Desired trajectory")
    ax.plot(*x_act, "b-", lw=1.5, label="Quadrotor path")
    ax.scatter(*x_act[:, 0], c="k", s=30, label="Start")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_zlabel("Z [m]  (e3 = down, paper convention)")
    ax.set_title("Geometric tracking control on SE(3) - Case I (elliptical helix)")
    ax.legend(loc="upper left")
    fig.tight_layout()
    return fig


def plot_convergence(t, ex, psi, eOmega):
    """
    Convergence of the tracking errors (log scale, so exponential decay
    appears as a straight line):
      |e_x|     position error
      Psi       attitude error function (0 = attitude equals desired attitude)
      |e_Omega| angular-velocity error
    """
    data = [(np.linalg.norm(ex, axis=1), "|e_x| [m]"),
            (psi, "Psi(R, Rd) [-]"),
            (np.linalg.norm(eOmega, axis=1), "|e_Omega| [rad/s]")]
    fig, axs = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for ax, (y, label) in zip(axs, data):
        ax.semilogy(t, np.maximum(y, 1e-14), "b-", lw=1.5)
        ax.set_ylabel(label)
        ax.grid(alpha=0.3, which="both")
    axs[0].set_title("Convergence of the tracking errors - Case I")
    axs[-1].set_xlabel("t [s]")
    fig.tight_layout()
    return fig


def settling_time(t, err, tol):
    """First time after which err stays below tol (None if it never does)."""
    above = np.where(err > tol)[0]
    if above.size == 0:
        return t[0]
    if above[-1] == len(t) - 1:
        return None
    return t[above[-1] + 1]


# =============================================================================
# Main - Case I of the paper
# =============================================================================
def main(t_final=10.0, show=True, outdir=None):
    outdir = Path(outdir) if outdir else Path(__file__).resolve().parent / "results"
    outdir.mkdir(parents=True, exist_ok=True)

    params = QuadrotorParams()
    gains = ControllerGains.paper_case_1(params.m)
    traj = HelixTrajectory()
    controller = GeometricController(params, gains, traj)
    dynamics = QuadrotorDynamics(params)

    # initial conditions of Case I: at the origin, at rest, R = I
    y0 = dynamics.pack(np.zeros(3), np.zeros(3), np.eye(3), np.zeros(3))

    t, Y = dynamics.simulate(controller, y0, t_final)

    x_act = Y[:, 0:3].T
    x_des = np.array([traj(ti).x for ti in t]).T

    # post-processing: errors and Psi at every output time
    ex, psi, eOm = [], [], []
    for ti, yi in zip(t, Y):
        x, v, R, Om = dynamics.unpack(yi)
        _, _, info = controller.compute(ti, x, v, R, Om, return_info=True)
        ex.append(info["ex"]); psi.append(info["Psi"]); eOm.append(info["eOmega"])
    ex, psi, eOm = np.array(ex), np.array(psi), np.array(eOm)
    ex_norm = np.linalg.norm(ex, axis=1)

    R_end = Y[-1, 6:15].reshape(3, 3)
    ts_x = settling_time(t, ex_norm, 0.01)
    ts_psi = settling_time(t, psi, 0.01)
    fmt = lambda v: "never" if v is None else f"{v:.2f} s"
    print(f"Psi(0)                      = {psi[0]:.4f}")
    print(f"|e_x(0)|                    = {ex_norm[0]:.4f} m")
    print(f"settling time |e_x| < 1 cm  = {fmt(ts_x)}")
    print(f"settling time Psi < 0.01    = {fmt(ts_psi)}")
    print(f"|e_x| at t = {t[-1]:.0f} s            = {ex_norm[-1]:.2e} m")
    print(f"|e_Omega| at t = {t[-1]:.0f} s        = {np.linalg.norm(eOm[-1]):.2e} rad/s")
    print(f"det(R_end), |R'R - I|       = {np.linalg.det(R_end):.12f}, "
          f"{np.linalg.norm(R_end.T @ R_end - np.eye(3)):.2e}")

    fig3d = plot_trajectory_3d(x_des, x_act)
    figc = plot_convergence(t, ex, psi, eOm)
    fig3d.savefig(outdir / "trajectory_3d.png", dpi=200)
    figc.savefig(outdir / "convergence.png", dpi=200)
    print(f"saved: {outdir / 'trajectory_3d.png'}\n       {outdir / 'convergence.png'}")
    if show:
        plt.show()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="SE(3) geometric tracking - Case I")
    ap.add_argument("--no-show", action="store_true",
                    help="only save the PNG files, do not open plot windows")
    ap.add_argument("--tfinal", type=float, default=10.0, help="simulation time [s]")
    args = ap.parse_args()
    main(t_final=args.tfinal, show=not args.no_show)