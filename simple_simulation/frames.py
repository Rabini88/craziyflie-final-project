"""z-down (Lee 2010) <-> z-up (Crazyflie firmware / Mellinger / Graefe / PyBullet) adapter.

See DECISIONS_LOG.md, Migration Guide M1.

P = diag(1, -1, -1) is a rotation by pi about x (det P = +1, P = P^T = P^-1).  It maps
  * world  z-down (x, y, z-down)          -> world z-up
  * body   forward-right-down (FRD)       -> forward-left-up (FLU)
so for the whole state:  x_up = P x,  v_up = P v,  R_up = P R P,  Omega_up = P Omega.
Scalars (thrust f [N], Psi) are unchanged.  Because P is its own inverse, to/from are identical.
"""
import numpy as np

P = np.diag([1.0, -1.0, -1.0])  # [Z-DOWN] the one matrix that encodes the convention change


def vec_to_zup(a):
    """Convert one vector from the z-down convention to z-up.

    Inputs:
        a : ndarray, shape (3,). Any world vector (position [m], velocity [m/s],
            acceleration [m/s^2], heading b1d [-]) or body vector (Omega [rad/s], M [N m]).
    Outputs:
        ndarray, shape (3,), same units, expressed in the z-up frame.
    Assumptions:
        Input is in Lee's z-down world frame or FRD body frame.
    """
    return P @ a


vec_from_zup = vec_to_zup   # P is its own inverse (same Inputs/Outputs, z-up -> z-down)


def rot_to_zup(R):
    """Convert an attitude DCM from z-down/FRD to z-up/FLU.

    Inputs:
        R : ndarray, shape (3, 3), DCM body(FRD) -> inertial(z-down), dimensionless.
    Outputs:
        ndarray, shape (3, 3), DCM body(FLU) -> inertial(z-up).
    Assumptions:
        R is a proper rotation matrix.
    """
    return P @ R @ P


rot_from_zup = rot_to_zup   # P is its own inverse


def state_to_zup(x, v, R, W):
    """Convert a full state from Lee's z-down convention to z-up.

    Inputs:
        x : ndarray (3,), position [m], inertial z-down.
        v : ndarray (3,), velocity [m/s], inertial z-down.
        R : ndarray (3, 3), attitude DCM body(FRD) -> inertial(z-down).
        W : ndarray (3,), body angular velocity [rad/s], FRD.
    Outputs:
        tuple (x_up [m], v_up [m/s], R_up [-], W_up [rad/s]) in z-up world / FLU body.
    Assumptions:
        Same origin; only axis directions change.
    """
    return P @ x, P @ v, P @ R @ P, P @ W


def state_from_zup(x, v, R, W):
    """Inverse of state_to_zup (z-up/FLU -> z-down/FRD). Same Inputs/Outputs with frames swapped."""
    return state_to_zup(x, v, R, W)
