"""Reference trajectories / scenarios.  All positions are in Lee's z-DOWN inertial frame [m]:
an altitude h above the origin is z = -h (see alt()).  Times in [s], angles in [rad].
"""
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .controller import Reference
from .dynamics import State

E1 = np.array([1.0, 0.0, 0.0])
Z3 = np.zeros(3)


def alt(h):
    """Altitude to z coordinate.

    Inputs:  h : float, altitude above the origin [m].
    Outputs: float, z coordinate [m] in the z-down frame (= -h).
    """
    return -h                                     # [Z-DOWN] altitude h -> z = -h


@dataclass(frozen=True)
class Scenario:
    """One runnable simulation case.

    Fields:
        ref         : callable t [s] -> Reference.
        s0          : State, initial condition (SI).
        duration    : float, simulated time [s], > 0.
        description : str, human-readable summary.
    """
    ref: Callable[[float], Reference]
    s0: State
    duration: float
    description: str


def _rest(x):
    """State at rest, level, at position x [m] (Outputs: State with v = 0, R = I, W = 0)."""
    return State(np.array(x, float), np.zeros(3), np.eye(3), np.zeros(3))


def _const(x_d, b1d=E1):
    """Constant set-point reference.

    Inputs:  x_d : sequence of 3 floats [m]; b1d : unit heading vector.
    Outputs: callable t [s] -> Reference with zero velocity and acceleration.
    """
    x_d = np.array(x_d, float)
    return lambda t: Reference(x_d, Z3, Z3, b1d)


# --- figure-8 (Lissajous 1:2) at 1 m altitude, period 4 s ---
_W8, _AX, _AY = 2 * np.pi / 4.0, 0.5, 0.25      # [rad/s], [m], [m]


def _figure8(t):
    """Figure-8 reference.  Inputs: t [s].  Outputs: Reference with analytic v_d [m/s], a_d [m/s^2]."""
    w = _W8
    x = np.array([_AX * np.sin(w * t), _AY * np.sin(2 * w * t), alt(1.0)])
    v = np.array([_AX * w * np.cos(w * t), 2 * w * _AY * np.cos(2 * w * t), 0.0])
    a = np.array([-_AX * w**2 * np.sin(w * t), -4 * w**2 * _AY * np.sin(2 * w * t), 0.0])
    return Reference(x, v, a, E1)


# --- Lee 2010 Sec. IV case (I): elliptical helix with rotating heading ---  [Z-DOWN] raw Lee coordinates
def _lee_helix(t):
    """Lee case (I).  Inputs: t [s].  Outputs: Reference; heading b1d rotates at pi rad/s."""
    p = np.pi
    x = np.array([0.4 * t, 0.4 * np.sin(p * t), 0.6 * np.cos(p * t)])
    v = np.array([0.4, 0.4 * p * np.cos(p * t), -0.6 * p * np.sin(p * t)])
    a = np.array([0.0, -0.4 * p**2 * np.sin(p * t), -0.6 * p**2 * np.cos(p * t)])
    return Reference(x, v, a, np.array([np.cos(p * t), np.sin(p * t), 0.0]))


# --- Lee 2010 Sec. IV case (II): recover from (almost) upside down ---  [Z-DOWN] z-up: use P R0 P
LEE_CASE2_R0 = np.array([[1.0, 0.0, 0.0],
                         [0.0, -0.9995, -0.0314],
                         [0.0, 0.0314, -0.9995]])
_flip_s0 = State(np.zeros(3), np.zeros(3), LEE_CASE2_R0.copy(), np.zeros(3))
_f8_ref0 = _figure8(0.0)

SCENARIOS = {
    "hover": Scenario(_const([0, 0, alt(1.0)]), _rest([0, 0, alt(1.0)]), 3.0,
                      "Hold 1 m altitude (should be perfectly still)."),
    "step": Scenario(_const([1.0, 0.5, alt(1.5)]), _rest([0, 0, alt(1.0)]), 5.0,
                     "Position step from (0,0,1 m) to (1,0.5,1.5 m)."),
    "figure8": Scenario(_figure8, State(_f8_ref0.x_d.copy(), _f8_ref0.v_d.copy(), np.eye(3), np.zeros(3)),
                        12.0, "Figure-8, 1 x 0.5 m, period 4 s, at 1 m altitude."),
    "lee_helix": Scenario(_lee_helix, _rest([0, 0, 0]), 10.0,
                          "Lee2010 case I: elliptical helix, heading rotating at pi rad/s."),
    "flip": Scenario(_const([0, 0, 0]), _flip_s0, 10.0,
                     "Lee2010 case II: start 178 deg from upright, recover and hold position. "
                     "With 'graefe' motors it falls ~19 m first (no negative thrust) - compare modes!"),
}
