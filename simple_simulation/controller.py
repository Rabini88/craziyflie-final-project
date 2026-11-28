"""Geometric tracking controller on SE(3), Lee 2010 Sec. III, Eqs. (6)-(16).

Inputs : state (x, v, R, W) and reference (x_d, v_d, a_d, b1d)
Outputs: total thrust f [N] and body moment M [N m] (body FRD, z-down convention).
Attitude is handled as a DCM throughout (no Euler angles, no quaternions; Lee Sec. III-E).
"""
from dataclasses import dataclass

import numpy as np

from .dynamics import State
from .params import Gains, Vehicle
from .so3 import hat, vee, psi

E2 = np.array([0.0, 1.0, 0.0])
E3 = np.array([0.0, 0.0, 1.0])


@dataclass
class Reference:
    """Desired trajectory sample at one instant (inertial z-down frame).

    Fields:
        x_d : ndarray (3,), desired position [m].
        v_d : ndarray (3,), desired velocity [m/s].
        a_d : ndarray (3,), desired acceleration (x_d double-dot) [m/s^2].
        b1d : ndarray (3,), desired heading direction of body axis b1 (unit vector, dimensionless).
    Assumptions:
        b1d must not be parallel to the desired thrust axis b3d (a guard handles it if it is).
    """
    x_d: np.ndarray
    v_d: np.ndarray
    a_d: np.ndarray
    b1d: np.ndarray


def desired_rates_fd(Rd, Rd_prev, Wd_prev, dt):
    """Omega_d and Omega_d-dot by finite differences of R_d (DECISIONS_LOG D6).

    Rd_dot = Rd hat(Omega_d)  =>  hat(Omega_d) ~ log(Rd_prev^T Rd)/dt ~ skew(Rd_prev^T Rd)/dt.

    Inputs:
        Rd      : ndarray (3, 3), desired attitude DCM now.
        Rd_prev : ndarray (3, 3) or None, desired attitude DCM one controller tick earlier.
        Wd_prev : ndarray (3,) or None, previous Omega_d [rad/s].
        dt      : float, controller period [s], > 0.
    Outputs:
        (Wd [rad/s], dWd [rad/s^2]), both ndarray (3,), in the desired body frame.
        Zeros when there is no history (first tick).
    Assumptions:
        Small rotation per tick (first-order log map). Swappable (Guide M2).
    """
    if Rd_prev is None:
        return np.zeros(3), np.zeros(3)
    Mrel = Rd_prev.T @ Rd
    Wd = vee(0.5 * (Mrel - Mrel.T)) / dt
    dWd = np.zeros(3) if Wd_prev is None else (Wd - Wd_prev) / dt
    return Wd, dWd


def desired_rates_zero(Rd, Rd_prev, Wd_prev, dt):
    """Ignore the attitude feed-forward: Omega_d = Omega_d-dot = 0 (Guide M2, option 2).

    Inputs/Outputs: same as desired_rates_fd (inputs unused; outputs are zeros [rad/s], [rad/s^2]).
    """
    return np.zeros(3), np.zeros(3)


class LeeController:
    """Lee 2010 geometric tracking controller.

    Inputs (constructor):
        veh           : Vehicle (m [kg], J [kg m^2], g [m/s^2]).
        gains         : Gains (kx [N/m], kv [N s/m], kR [N m], kW [N m s/rad]).
        dt_c          : float, controller period [s] (2e-3 s = 500 Hz in sim.py).
        desired_rates : callable with the signature of desired_rates_fd.
    Assumptions:
        update() is called exactly once every dt_c (needed by the finite differences).
    """

    def __init__(self, veh: Vehicle, gains: Gains, dt_c: float, desired_rates=desired_rates_fd):
        self.veh, self.k, self.dt_c = veh, gains, dt_c
        self.desired_rates = desired_rates
        self._Rd_prev = None
        self._Wd_prev = None
        self._b3d_prev = E3.copy()   # [Z-DOWN] hover: b3d points down (z-up: also +e3, since b3 is up there)
        self._b2d_prev = E2.copy()

    def update(self, s: State, ref: Reference):
        """Compute thrust and moment for the current state and reference.

        Inputs:
            s   : State (x [m], v [m/s], R DCM, W [rad/s]), z-down / FRD.
            ref : Reference (x_d [m], v_d [m/s], a_d [m/s^2], b1d unit vector).
        Outputs:
            f    : float, total thrust [N] along -b3, Lee (15). Negative when the drone is
                   more than 90 deg from the desired attitude (motors.py handles that).
            M    : ndarray (3,), body moment [N m], FRD, Lee (16).
            info : dict for logging: ex [m], ev [m/s], eR [-], eW [rad/s], Rd (DCM),
                   Wd [rad/s], psi [-].
        Assumptions:
            Guards: if the force vector A = 0 (Lee (13) violated) the previous b3d is kept;
            if b1d is parallel to b3d the previous b2d is kept.
        """
        m, g, J, k = self.veh.m, self.veh.g, self.veh.J, self.k
        R, W = s.R, s.W

        ex = s.x - ref.x_d                                          # Lee (6)
        ev = s.v - ref.v_d                                          # Lee (7)

        # Force vector inside Lee (12) and (15): the thrust force we wish we had [N]
        A = -k.kx * ex - k.kv * ev - m * g * E3 + m * ref.a_d       # [Z-DOWN]  "- m g e3"
        nA = np.linalg.norm(A)
        if nA > 1e-9:                                               # Lee (13) assumption; guard
            b3d = -A / nA                                           # Lee (12) [Z-DOWN] leading minus
        else:
            b3d = self._b3d_prev
        self._b3d_prev = b3d

        # Desired attitude  R_d = [b2d x b3d, b2d, b3d],  b2d = b3d x b1d / |b3d x b1d|
        c = np.cross(b3d, ref.b1d)
        nc = np.linalg.norm(c)
        if nc > 1e-6:                                               # b1d not parallel to b3d; guard
            b2d = c / nc
        else:
            b2d = self._b2d_prev - (self._b2d_prev @ b3d) * b3d     # keep previous, re-project
            b2d /= np.linalg.norm(b2d)
        self._b2d_prev = b2d
        Rd = np.column_stack([np.cross(b2d, b3d), b2d, b3d])

        Wd, dWd = self.desired_rates(Rd, self._Rd_prev, self._Wd_prev, self.dt_c)
        self._Rd_prev, self._Wd_prev = Rd, Wd

        eR = 0.5 * vee(Rd.T @ R - R.T @ Rd)                         # Lee (10)
        eW = W - R.T @ Rd @ Wd                                      # Lee (11)

        f = -A @ (R @ E3)                                           # Lee (15) [Z-DOWN] leading minus
        M = (-k.kR * eR - k.kW * eW + np.cross(W, J @ W)            # Lee (16)
             - J @ (hat(W) @ R.T @ Rd @ Wd - R.T @ Rd @ dWd))

        info = dict(ex=ex, ev=ev, eR=eR, eW=eW, Rd=Rd, Wd=Wd, psi=psi(R, Rd))
        return f, M, info
