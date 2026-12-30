import numpy as np


class MinimumSnapTrajectory:
    """Piecewise 7th-order Minimum-Snap trajectory generator through 3D waypoints."""

    def __init__(self, waypoints: np.ndarray, segment_times: np.ndarray, yaw_angles: np.ndarray = None):
        self.waypoints = np.asarray(waypoints, dtype=float)
        self.T = np.asarray(segment_times, dtype=float)
        self.n_seg = len(self.T)
        self.t_knots = np.concatenate([[0.0], np.cumsum(self.T)])
        self.total_time = self.t_knots[-1]
        self.yaw_angles = np.zeros(self.n_seg + 1) if yaw_angles is None else np.asarray(yaw_angles, dtype=float)

        self.coeffs_xyz = np.array([self._solve_1d(self.waypoints[:, ax]) for ax in range(3)])
        self.coeffs_yaw = self._solve_1d(self.yaw_angles)

    @staticmethod
    def _basis_row(tau: float, deriv: int, scale: float) -> np.ndarray:
        row = np.zeros(8)
        for i in range(deriv, 8):
            c = np.prod([i - m for m in range(deriv)])
            row[i] = c * (tau ** (i - deriv)) * scale
        return row

    def _solve_1d(self, pts: np.ndarray) -> np.ndarray:
        N = self.n_seg
        A = np.zeros((8 * N, 8 * N))
        b = np.zeros(8 * N)
        r = 0

        # 1. מעבר מדויק בנקודות הציון (תחילה וסוף של כל מקטע)
        for k in range(N):
            A[r, 8*k:8*(k+1)] = self._basis_row(0.0, 0, 1.0)
            b[r] = pts[k]
            r += 1
            A[r, 8*k:8*(k+1)] = self._basis_row(1.0, 0, 1.0)
            b[r] = pts[k + 1]
            r += 1

        # 2. תנאי שפה: מהירות, תאוצה ו-Jerk שווים לאפס בהמראה ובנחיתה
        for d in [1, 2, 3]:
            A[r, 0:8] = self._basis_row(0.0, d, 1.0 / (self.T[0] ** d))
            r += 1
            A[r, 8*(N-1):8*N] = self._basis_row(1.0, d, 1.0 / (self.T[-1] ** d))
            r += 1

        # 3. רציפות נגזרות 1..6 בין מקטעים סמוכים
        for k in range(N - 1):
            for d in range(1, 7):
                A[r, 8*k:8*(k+1)] = self._basis_row(1.0, d, 1.0 / (self.T[k] ** d))
                A[r, 8*(k+1):8*(k+2)] = -self._basis_row(0.0, d, 1.0 / (self.T[k+1] ** d))
                r += 1

        return np.linalg.solve(A, b).reshape((N, 8))

    def evaluate(self, t: float) -> dict:
        if t >= self.total_time:
            psi = self.yaw_angles[-1]
            return {
                "xd": self.waypoints[-1].copy(), "vd": np.zeros(3), "ad": np.zeros(3),
                "jd": np.zeros(3), "sd": np.zeros(3),
                "b1d": np.array([np.cos(psi), np.sin(psi), 0.0]),
                "b1d_dot": np.zeros(3), "b1d_ddot": np.zeros(3),
            }

        t = max(0.0, t)
        k = min(np.searchsorted(self.t_knots, t, side="right") - 1, self.n_seg - 1)
        Tk = self.T[k]
        tau = (t - self.t_knots[k]) / Tk

        derivs = np.zeros((5, 3))
        for d in range(5):
            basis = self._basis_row(tau, d, 1.0 / (Tk ** d))
            for ax in range(3):
                derivs[d, ax] = np.dot(self.coeffs_xyz[ax, k], basis)

        psi = np.dot(self.coeffs_yaw[k], self._basis_row(tau, 0, 1.0))
        psi_dot = np.dot(self.coeffs_yaw[k], self._basis_row(tau, 1, 1.0 / Tk))
        psi_ddot = np.dot(self.coeffs_yaw[k], self._basis_row(tau, 2, 1.0 / (Tk ** 2)))
        cp, sp = np.cos(psi), np.sin(psi)

        return {
            "xd": derivs[0], "vd": derivs[1], "ad": derivs[2],
            "jd": derivs[3], "sd": derivs[4],
            "b1d": np.array([cp, sp, 0.0]),
            "b1d_dot": np.array([-sp * psi_dot, cp * psi_dot, 0.0]),
            "b1d_ddot": np.array([
                -cp * (psi_dot**2) - sp * psi_ddot,
                -sp * (psi_dot**2) + cp * psi_ddot,
                0.0,
            ]),
        }