"""Small rotation helpers (no dependencies beyond numpy). Quaternions are (x, y, z, w)."""
import numpy as np


def hat(w):
    """Skew matrix: hat(w) @ u == cross(w, u)."""
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def rot_to_quat_xyzw(R):
    """Rotation matrix (body -> world) -> quaternion (x, y, z, w) with w >= 0."""
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q if w >= 0 else -q


def quat_xyzw_to_rot(q):
    """Quaternion (x, y, z, w) -> rotation matrix (body -> world)."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def expm_so3(phi):
    """Rotation matrix for a rotation vector phi [rad] (Rodrigues)."""
    phi = np.asarray(phi, float)
    th = np.linalg.norm(phi)
    if th < 1e-12:
        return np.eye(3) + hat(phi)
    K = hat(phi / th)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


# z-down (Lee 2010: world z-down, body forward-right-down) <-> z-up (firmware, PyBullet: world
# z-up, body forward-left-up). P is a rotation by pi about x and is its own inverse.
P_ZDOWN = np.diag([1.0, -1.0, -1.0])


def vec_zdown_to_zup(a):
    """Any world or body vector (position, velocity, acceleration, Omega) z-down <-> z-up."""
    return P_ZDOWN @ np.asarray(a, float)


def rot_zdown_to_zup(R):
    """Attitude DCM z-down/FRD <-> z-up/FLU: R_up = P R P."""
    return P_ZDOWN @ np.asarray(R, float) @ P_ZDOWN
