"""Rotor allocation and motor dynamics for the Crazyflie "x" layout.

Lee 2010 Eq. (1) is a "+" layout, so we use Graefe 2026 Eqs. (5)-(10) instead (DECISIONS_LOG D4).
Graefe's body frame is z-up FLU; the rest of this simulator is Lee's z-down FRD, so the
conversion happens here, at the boundary, with frames.P.

Rotor numbering / positions (FLU, Graefe (8)), matches the Crazyflie M1..M4:
    M1 (+l/2, -l/2) front-right   M2 (-l/2, -l/2) rear-right
    M3 (-l/2, +l/2) rear-left     M4 (+l/2, +l/2) front-left
"""
import numpy as np

from .frames import P
from .params import Vehicle

YAW_SIGNS = np.array([-1.0, 1.0, -1.0, 1.0])     # Graefe (7), row [0 -1 1 -1 1]


def rotor_xy(veh: Vehicle):
    """Rotor positions in the body plane (FLU).

    Inputs:
        veh : Vehicle (uses ell [m]).
    Outputs:
        (x, y) : two ndarrays, shape (4,), rotor coordinates [m] for M1..M4, FLU body frame.
    Assumptions:
        Square "x" frame, CoM at the centre.
    """
    h = veh.ell / 2
    x = np.array([h, -h, -h, h])
    y = np.array([-h, -h, h, h])
    return x, y


def mixer_matrix(veh: Vehicle) -> np.ndarray:
    """Allocation matrix: [f, tau_x, tau_y, tau_z]_FLU = A @ F_rotors, Graefe (6)-(8).

    Inputs:
        veh : Vehicle (uses ell [m], kappa [m]).
    Outputs:
        ndarray (4, 4). Row 0 maps rotor thrusts [N] to total thrust [N]; rows 1-3 to body
        moments [N m] in FLU.
    Assumptions:
        Yaw row linearised at hover (tau_z,i = +-kappa F_i); used for allocation only.
    """
    x, y = rotor_xy(veh)
    return np.vstack([np.ones(4),
                      y,                          # Graefe (8) row 1:  tau_x =  sum y_i F_i
                      -x,                         # Graefe (8) row 2:  tau_y = -sum x_i F_i
                      veh.kappa * YAW_SIGNS])


def allocate_moment_priority(A_inv, f, M_flu, F_max):
    """Rotor thrusts in [0, F_max] that keep the moment M first, then get as close to f as possible.

    Plain clipping fails when Lee (15) asks for f < 0 (vehicle upside down): every rotor clips to 0
    and the righting moment is lost too, so the drone never turns over.  Here the moment-only part
    is computed first (scaled down only if even that doesn't fit), then a common offset c (the
    collective) is chosen as close to f/4 as the limits allow.  (DECISIONS_LOG D4b.)

    Inputs:
        A_inv : ndarray (4, 4), inverse of mixer_matrix.
        f     : float, desired total thrust [N]; any real value (may be negative).
        M_flu : ndarray (3,), desired body moment [N m], FLU frame.
        F_max : float, max thrust per rotor [N], > 0.
    Outputs:
        ndarray (4,), rotor thrusts [N], each in [0, F_max].
    Assumptions:
        Moment has priority over total thrust when the request is infeasible.
    """
    Fm = A_inv @ np.concatenate([[0.0], M_flu])       # moment-only part, sums to ~0 thrust
    span = Fm.max() - Fm.min()
    if span > F_max:
        Fm *= F_max / span
    c = np.clip(f / 4, -Fm.min(), F_max - Fm.max())
    return Fm + c


class MotorModel:
    """Four-rotor actuator model.

    mode="ideal":  exactly Lee 2010's actuator model, Lee (1): rotor thrusts are set directly,
                   unlimited and may be NEGATIVE (as in Lee Fig. 5(e)); yaw torque = kappa * F_i.
    mode="graefe": real motors. Thrust limited to [0, F_max] with moment-priority allocation,
                   first-order rotor-speed dynamics Graefe (5), nonlinear thrust/torque
                   Graefe (9), (10), and rotor-inertia reaction torque Graefe (7).

    Inputs (constructor):
        veh  : Vehicle.
        mode : str, "ideal" or "graefe" (ValueError otherwise).
    State (attributes):
        Omega     : ndarray (4,), rotor speeds [rad/s], initialised at hover.
        Omega_dot : ndarray (4,), rotor accelerations [rad/s^2].
        u         : ndarray (4,), motor commands, dimensionless in [0, 1].
        F_cmd     : ndarray (4,), commanded rotor thrusts [N] ("ideal" mode).
    Assumptions:
        Command held constant between set_command calls (zero-order hold).
    """

    MODES = ("ideal", "graefe")

    def __init__(self, veh: Vehicle, mode: str = "ideal"):
        if mode not in self.MODES:
            raise ValueError(f"mode must be one of {self.MODES}, got {mode!r}")
        self.veh, self.mode = veh, mode
        self.A_inv = np.linalg.inv(mixer_matrix(veh))
        # Monotone part of Graefe (9) for inverting thrust -> Omega (below s~0.079 it is negative)
        s = np.linspace(0.08, 1.0, 4001)
        self._tab_F = veh.thrust(s * veh.sigma)
        self._tab_Om = s * veh.sigma
        self.Omega = np.full(4, veh.omega_hover)
        self.u = self.Omega / veh.K_motor
        self.Omega_dot = np.zeros(4)
        self.F_cmd = np.full(4, veh.m * veh.g / 4)

    def thrust_to_omega(self, F):
        """Invert Graefe (9) by table interpolation.

        Inputs:
            F : float or ndarray, rotor thrust [N], expected in [0, F_max].
        Outputs:
            float or ndarray, rotor speed [rad/s] (0 for F below the table, sigma above).
        Assumptions:
            Uses the monotone branch s in [0.08, 1] of the thrust curve.
        """
        return np.interp(F, self._tab_F, self._tab_Om, left=0.0)

    def set_command(self, f: float, M_frd: np.ndarray) -> None:
        """Allocate a total thrust and body moment to the four rotors.

        Inputs:
            f     : float, desired total thrust [N] (may be negative; see mode).
            M_frd : ndarray (3,), desired body moment [N m], FRD frame (Lee convention).
        Outputs:
            None. Updates self.u (and self.F_cmd in "ideal" mode).
        Assumptions:
            Called at the controller rate; held until the next call.
        """
        M_flu = P @ M_frd                                    # [Z-DOWN] FRD -> FLU
        if self.mode == "ideal":
            self.F_cmd = self.A_inv @ np.concatenate([[f], M_flu])   # Lee (1) inverted, unlimited
            F_lim = np.clip(self.F_cmd, 0.0, self.veh.F_max)          # u only for logging
        else:
            F_lim = allocate_moment_priority(self.A_inv, f, M_flu, self.veh.F_max)
        self.u = np.clip(self.thrust_to_omega(F_lim) / self.veh.K_motor, 0.0, 1.0)

    def step(self, dt: float):
        """Advance the motors by dt with the command held constant.

        Inputs:
            dt : float, time step [s], > 0 (1e-3 s in sim.py).
        Outputs:
            f        : float, actual total thrust [N] along -b3.
            M_frd    : ndarray (3,), actual body moment [N m], FRD frame.
            F_rotors : ndarray (4,), actual thrust of each rotor [N].
        Assumptions:
            "graefe": linear motor ODE solved exactly over dt; "ideal": instantaneous.
        """
        veh = self.veh
        x, y = rotor_xy(veh)
        if self.mode == "ideal":
            F = self.F_cmd
            tau_z = veh.kappa * (YAW_SIGNS @ F)               # Lee (1): tau_i = +-c_tf f_i
        else:
            Om_ss = veh.K_motor * self.u                      # Graefe (5) steady state
            # Graefe (5): dOmega/dt = -Omega/T + K u/T, solved exactly over dt (linear ODE)
            Om_new = Om_ss + (self.Omega - Om_ss) * np.exp(-dt / veh.T_motor)
            self.Omega_dot = (Om_new - self.Omega) / dt
            self.Omega = Om_new
            F = veh.thrust(self.Omega)                        # Graefe (9)
            tau_z = YAW_SIGNS @ (veh.drag_torque(self.Omega) + veh.Jm * self.Omega_dot)  # Graefe (7),(10)
        tau_flu = np.array([y @ F, -x @ F, tau_z])            # Graefe (7),(8)
        return float(F.sum()), P @ tau_flu, F.copy()          # [Z-DOWN] FLU -> FRD
