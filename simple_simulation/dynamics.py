"""Quadrotor rigid-body dynamics on SE(3), exactly Lee 2010 Eqs. (2)-(5).

Conventions (Lee 2010 Sec. II, DECISIONS_LOG D2):
  inertial frame z-DOWN (gravity = +g e3); body frame forward-right-down; thrust f acts along -b3.
  R (DCM) maps body -> inertial; W (= Omega) is the body angular velocity.
"""
from dataclasses import dataclass

import numpy as np

from .params import Vehicle
from .so3 import hat, orthonormalize

E3 = np.array([0.0, 0.0, 1.0])


@dataclass
class State:
    """Rigid-body state (12 degrees of freedom, 18 numbers).

    Fields:
        x : ndarray (3,), CoM position [m], inertial frame (z-down; altitude = -x[2]).
        v : ndarray (3,), CoM velocity [m/s], inertial frame.
        R : ndarray (3, 3), attitude DCM body(FRD) -> inertial, proper rotation matrix.
        W : ndarray (3,), angular velocity Omega [rad/s], body frame (FRD).
    """
    x: np.ndarray
    v: np.ndarray
    R: np.ndarray
    W: np.ndarray

    def copy(self):
        """Deep copy (Outputs: new State with copied arrays)."""
        return State(self.x.copy(), self.v.copy(), self.R.copy(), self.W.copy())


def derivative(s: State, f: float, M: np.ndarray, veh: Vehicle):
    """Time derivative of the state, Lee (2)-(5).

    Inputs:
        s   : State (SI, see State).
        f   : float, total thrust [N] along -b3 (Lee allows any sign).
        M   : ndarray (3,), body moment [N m], FRD frame.
        veh : Vehicle (m [kg], J [kg m^2], g [m/s^2]).
    Outputs:
        (dx [m/s], dv [m/s^2], dR [1/s] (3x3), dW [rad/s^2]).
    Assumptions:
        Rigid body, no aerodynamic drag, no ground; z-down inertial frame.
    """
    dx = s.v                                                     # Lee (2)
    dv = veh.g * E3 - (f / veh.m) * (s.R @ E3)                   # Lee (3) [Z-DOWN]  m v' = m g e3 - f R e3
    dR = s.R @ hat(s.W)                                          # Lee (4)
    dW = np.linalg.solve(veh.J, M - np.cross(s.W, veh.J @ s.W))  # Lee (5)  J W' + W x J W = M
    return dx, dv, dR, dW


def rk4_step(s: State, f: float, M: np.ndarray, veh: Vehicle, dt: float) -> State:
    """Advance the state by one classic RK4 step, then project R back onto SO(3).

    Inputs:
        s   : State at time t.
        f   : float, total thrust [N], held constant over the step.
        M   : ndarray (3,), body moment [N m], FRD, held constant over the step.
        veh : Vehicle.
        dt  : float, step size [s], > 0 (1e-3 s in sim.py).
    Outputs:
        State at time t + dt (R orthonormalised).
    Assumptions:
        Zero-order hold on (f, M) over dt.
    """
    def add(s, k, h):
        """State s + h * k, where k = (dx, dv, dR, dW) from derivative() and h [s] is a sub-step."""
        return State(s.x + h * k[0], s.v + h * k[1], s.R + h * k[2], s.W + h * k[3])

    k1 = derivative(s, f, M, veh)
    k2 = derivative(add(s, k1, dt / 2), f, M, veh)
    k3 = derivative(add(s, k2, dt / 2), f, M, veh)
    k4 = derivative(add(s, k3, dt), f, M, veh)
    k = [(a + 2 * b + 2 * c + d) / 6 for a, b, c, d in zip(k1, k2, k3, k4)]
    out = add(s, k, dt)
    out.R = orthonormalize(out.R)
    return out
