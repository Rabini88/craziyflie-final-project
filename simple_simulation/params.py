"""Vehicle parameters (Crazyflie 2.1 Brushless) and controller gains.

Sources: Graefe 2026 Table II and Eqs. (9)-(10); Lee 2010 Sec. IV for the gains.
See DECISIONS_LOG.md D3 (parameters) and D5 (gain scaling).
This is the single place to change when our own system identification (Spec Task Two) is done.
All values in SI units.
"""
from dataclasses import dataclass
from functools import cached_property

import numpy as np
from scipy.optimize import brentq


@dataclass(frozen=True)
class Vehicle:
    """Physical parameters of the quadrotor (all SI).

    Fields:
        m           : float, mass [kg], > 0.
        J           : ndarray (3, 3), inertia about the CoM in body axes [kg m^2], symmetric
                      positive definite (diagonal -> identical in FRD and FLU).
        ell         : float, frame width [m]; rotors at (+-ell/2, +-ell/2), Graefe (8).
        T_motor     : float, motor time constant [s], Graefe (5).
        K_motor     : float, motor gain [rad/s]: steady-state rotor speed = K_motor * u, u in [0, 1].
        Jm          : float, rotor inertia [kg m^2], Graefe (7).
        sigma       : float, normalisation speed of Graefe (9)-(10) [rad/s].
        g           : float, gravitational acceleration [m/s^2].
        thrust_poly : tuple of 4 floats, coefficients of F(s) [N], s = Omega/sigma, highest power first.
        torque_poly : tuple of 4 floats, coefficients of tau_f(s) [N m], same convention.
    Assumptions:
        Rigid body, CoM at the geometric centre, identical rotors, no aerodynamic drag.
    """
    m: float
    J: np.ndarray
    ell: float
    T_motor: float
    K_motor: float
    Jm: float
    sigma: float = 2.9e3
    g: float = 9.81
    thrust_poly: tuple = (-0.23, 0.562, -0.043, 0.0)               # Graefe (9) [N]
    torque_poly: tuple = (-3.4e-4, 8.7e-4, 2.9e-4, 0.0)            # Graefe (10) [N m]

    def thrust(self, Omega):
        """Rotor thrust from rotor speed, Graefe (9).

        Inputs:
            Omega : float or ndarray, rotor speed(s) [rad/s], valid range [0, K_motor].
        Outputs:
            float or ndarray (same shape), thrust per rotor [N].
        Assumptions:
            Static (steady-state) propeller curve; negative for Omega < ~0.079 sigma (fit artefact).
        """
        return np.polyval(self.thrust_poly, np.asarray(Omega) / self.sigma)

    def drag_torque(self, Omega):
        """Rotor aerodynamic/friction reaction torque, Graefe (10).

        Inputs:
            Omega : float or ndarray, rotor speed(s) [rad/s], valid range [0, K_motor].
        Outputs:
            float or ndarray (same shape), torque magnitude per rotor [N m].
        Assumptions:
            Static curve; sign (spin direction) is applied by the caller.
        """
        return np.polyval(self.torque_poly, np.asarray(Omega) / self.sigma)

    @cached_property
    def F_max(self):
        """Maximum thrust per rotor [N], at u = 1 (Omega = K_motor)."""
        return float(self.thrust(self.K_motor))

    @cached_property
    def omega_hover(self):
        """Rotor speed [rad/s] at which four rotors carry the weight m*g.

        Assumptions: hover is reachable, i.e. 4*F_max > m*g (raises ValueError otherwise).
        """
        f = lambda s: np.polyval(self.thrust_poly, s) - self.m * self.g / 4
        return brentq(f, 0.1, 1.0) * self.sigma

    @cached_property
    def kappa(self):
        """Yaw torque per unit thrust at hover [m] (linearisation used only for allocation, D4)."""
        return float(self.drag_torque(self.omega_hover) / self.thrust(self.omega_hover))


def crazyflie_brushless(guards: bool = True) -> Vehicle:
    """Crazyflie 2.1 Brushless parameters, Graefe 2026 Table II.

    Inputs:
        guards : bool. True -> configuration with propeller guards (m = 0.044 kg);
                 False -> values in parentheses in Table II (m = 0.040 kg).
    Outputs:
        Vehicle with SI parameters.
    Assumptions:
        Values as identified by Graefe et al.; replace with our own system identification later.
    """
    if guards:
        m, J = 0.044, np.diag([3.3e-5, 3.6e-5, 5.9e-5])
    else:
        m, J = 0.040, np.diag([1.8e-5, 2.4e-5, 3.0e-5])
    return Vehicle(m=m, J=J, ell=0.0707, T_motor=0.05, K_motor=2.9e3, Jm=0.5e-7)


@dataclass(frozen=True)
class Gains:
    """Positive scalar gains of Lee's controller, Lee (12), (15), (16).

    Fields:
        kx : float, position gain [N/m].
        kv : float, velocity gain [N s/m].
        kR : float, attitude gain [N m] (per unit of the dimensionless e_R).
        kW : float, angular-rate gain [N m s/rad] (k_Omega in the paper).
    """
    kx: float
    kv: float
    kR: float
    kW: float


# Lee 2010 Sec. IV vehicle and gains
LEE_M = 4.34                         # [kg]
LEE_J_REF = (0.0820 + 0.0845) / 2    # mean roll/pitch inertia [kg m^2]
LEE_KX_PER_M, LEE_KV_PER_M, LEE_KR, LEE_KW = 16.0, 5.6, 8.81, 2.54


def lee_gains_scaled(veh: Vehicle) -> Gains:
    """Lee 2010's gains rescaled so the closed loop keeps the same natural frequency and damping.

    Inputs:
        veh : Vehicle (uses m [kg] and J [kg m^2]).
    Outputs:
        Gains (SI units, see Gains).
    Assumptions:
        Translational: Lee writes kx = 16 m, kv = 5.6 m -> keep, with our m (omega_n = 4 rad/s).
        Rotational: omega_n^2 = kR/J, zeta = kW / (2 sqrt(kR J)) -> scale kR, kW by J_cf / J_lee,
        with J = mean(Jxx, Jyy).  (DECISIONS_LOG D5.)
    """
    J_ref = (veh.J[0, 0] + veh.J[1, 1]) / 2
    s = J_ref / LEE_J_REF
    return Gains(kx=LEE_KX_PER_M * veh.m, kv=LEE_KV_PER_M * veh.m,
                 kR=LEE_KR * s, kW=LEE_KW * s)
