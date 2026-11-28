"""Small SO(3) toolbox used by Lee 2010 (rotation matrices / DCM only, no Euler angles).

hat / vee are defined in Lee 2010 Sec. II, below Eq. (5):
    "the hat map  ^ : R^3 -> so(3) is defined by the condition that  x^ y = x × y".
"""
import numpy as np


def hat(w):
    """Skew-symmetric (cross-product) matrix of a 3-vector.

    Inputs:
        w : ndarray, shape (3,). Any units (commonly angular velocity [rad/s]).
    Outputs:
        ndarray, shape (3, 3), same units as w. Satisfies hat(w) @ y == np.cross(w, y).
    Assumptions:
        None (pure linear algebra).
    """
    return np.array([[0.0, -w[2], w[1]],
                     [w[2], 0.0, -w[0]],
                     [-w[1], w[0], 0.0]])


def vee(S):
    """Inverse of hat: extract the 3-vector from a skew-symmetric matrix (Lee 2010, Eq. (9) text).

    Inputs:
        S : ndarray, shape (3, 3), skew-symmetric (S = -S^T). Any units.
    Outputs:
        ndarray, shape (3,), same units as S.
    Assumptions:
        Only S[2,1], S[0,2], S[1,0] are read; pass a skew-symmetric matrix.
    """
    return np.array([S[2, 1], S[0, 2], S[1, 0]])


def orthonormalize(R):
    """Project a nearly-rotation matrix back onto SO(3) (closest in Frobenius norm, via SVD).

    Inputs:
        R : ndarray, shape (3, 3), dimensionless; approximately orthonormal (e.g. after an RK4 step).
    Outputs:
        ndarray, shape (3, 3): a proper rotation matrix (R^T R = I, det R = +1).
    Assumptions:
        R is close to a rotation; RK4 does not preserve R^T R = I exactly, so
        dynamics.rk4_step calls this after every step.
    """
    U, _, Vt = np.linalg.svd(R)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def psi(R, Rd):
    """Attitude error function, Lee (8): Psi = 1/2 tr[I - Rd^T R] = 1 - cos(theta).

    Inputs:
        R  : ndarray, shape (3, 3), actual attitude (DCM, body -> inertial), dimensionless.
        Rd : ndarray, shape (3, 3), desired attitude (DCM, body -> inertial), dimensionless.
    Outputs:
        float, dimensionless, in [0, 2]. 0 = aligned, 1 = 90 deg error, 2 = 180 deg (upside down).
    Assumptions:
        R and Rd are proper rotation matrices.
    """
    return 0.5 * np.trace(np.eye(3) - Rd.T @ R)


def rot_x(a):
    """Rotation matrix for a rotation by angle a about the x axis.

    Inputs:
        a : float, angle [rad], any real value.
    Outputs:
        ndarray, shape (3, 3), proper rotation matrix (DCM).
    Assumptions:
        Right-handed rotation (positive a turns y toward z).
    """
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
