"""Simulation loop: controller at dt_c (zero-order hold) -> motors -> RK4 rigid body at dt
(DECISIONS_LOG D7).  All quantities SI.
"""
import numpy as np

from .controller import LeeController, desired_rates_fd, desired_rates_zero
from .dynamics import rk4_step
from .motors import MotorModel
from .params import crazyflie_brushless, lee_gains_scaled
from .trajectories import Scenario

RATES = {"fd": desired_rates_fd, "zero": desired_rates_zero}


def _finite(s):
    """True if every entry of State s is finite (Outputs: bool)."""
    return all(np.all(np.isfinite(a)) for a in (s.x, s.v, s.R, s.W))


def simulate(scenario: Scenario, veh=None, gains=None, motor_mode="ideal", rates="fd",
             dt=1e-3, dt_c=2e-3) -> dict:
    """Run one scenario.

    Inputs:
        scenario   : Scenario (reference, initial State, duration [s]).
        veh        : Vehicle or None (default: crazyflie_brushless()).
        gains      : Gains or None (default: lee_gains_scaled(veh)).
        motor_mode : str, "ideal" (Lee's assumption) or "graefe" (real motors).
        rates      : str, "fd" (finite-difference Omega_d) or "zero" (no feed-forward).
        dt         : float, physics (RK4) step [s], default 1e-3 (1 kHz).
        dt_c       : float, controller period [s], default 2e-3 (500 Hz); should be a multiple of dt.
    Outputs:
        dict of numpy arrays, one row per controller tick (N = duration/dt_c):
            t [s] (N,), x [m] (N,3), v [m/s] (N,3), R DCM (N,3,3), W [rad/s] (N,3),
            x_d [m] (N,3), b1d [-] (N,3), psi [-] (N,), ex [m] (N,3), eR [-] (N,3),
            eW [rad/s] (N,3), Wd [rad/s] (N,3), f [N] (N,) commanded, M [N m] (N,3) commanded FRD,
            f_act [N] (N,), M_act [N m] (N,3) applied FRD, F_rotors [N] (N,4), u [-] (N,4) in [0,1].
        Positions are z-down (altitude = -x[:, 2]).
    Assumptions:
        Controller and motor command held constant between controller ticks.
    Raises:
        FloatingPointError if the state becomes non-finite (message gives the time).
    """
    veh = veh or crazyflie_brushless()
    gains = gains or lee_gains_scaled(veh)
    ctrl = LeeController(veh, gains, dt_c, desired_rates=RATES[rates])
    motors = MotorModel(veh, motor_mode)

    n_steps = int(round(scenario.duration / dt))
    every = int(round(dt_c / dt))
    s = scenario.s0.copy()
    log = {k: [] for k in ("t x v R W x_d b1d psi ex eR eW Wd f M f_act M_act F_rotors u").split()}

    for i in range(n_steps):
        t = i * dt
        if not _finite(s):
            raise FloatingPointError(f"non-finite state at t={t:.3f} s")
        if i % every == 0:
            ref = scenario.ref(t)
            f_cmd, M_cmd, info = ctrl.update(s, ref)
            motors.set_command(f_cmd, M_cmd)
            log_now = True
        f_act, M_act, F_rot = motors.step(dt)
        if log_now:
            for k, val in (("t", t), ("x", s.x), ("v", s.v), ("R", s.R), ("W", s.W),
                           ("x_d", ref.x_d), ("b1d", ref.b1d), ("psi", info["psi"]),
                           ("ex", info["ex"]), ("eR", info["eR"]), ("eW", info["eW"]),
                           ("Wd", info["Wd"]), ("f", f_cmd), ("M", M_cmd), ("f_act", f_act),
                           ("M_act", M_act), ("F_rotors", F_rot), ("u", motors.u.copy())):
                log[k].append(np.copy(val))
            log_now = False
        s = rk4_step(s, f_act, M_act, veh, dt)

    if not _finite(s):
        raise FloatingPointError(f"non-finite state at t={scenario.duration:.3f} s")
    return {k: np.array(v) for k, v in log.items()}
