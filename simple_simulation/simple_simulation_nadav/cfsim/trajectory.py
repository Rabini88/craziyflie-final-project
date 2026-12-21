"""
Reference trajectories (the "where should I be now?" for the controller).

Each trajectory returns, for time t:
    pos [m], vel [m/s], acc [m/s^2], yaw [rad], yaw_rate [rad/s]
Giving vel and acc too lets the Mellinger controller use feedforward.
"""
from dataclasses import dataclass
import numpy as np


@dataclass
class RefPoint:
    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    yaw: float = 0.0
    yaw_rate: float = 0.0


def _smoothstep(t, t0, t1):
    """Minimum-jerk blend from 0 to 1 between t0 and t1. Returns (s, s_dot, s_ddot)."""
    if t <= t0:
        return 0.0, 0.0, 0.0
    if t >= t1:
        return 1.0, 0.0, 0.0
    T = t1 - t0
    tau = (t - t0) / T
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    sd = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T
    sdd = (60 * tau - 180 * tau**2 + 120 * tau**3) / T**2
    return s, sd, sdd


class Trajectory:
    def __init__(self, kind="figure8", hover_height=1.0, takeoff_time=3.0):
        self.kind = kind
        self.h = hover_height
        self.t_to = takeoff_time
        self.t_start = takeoff_time + 1.0   # small pause after takeoff

    def __call__(self, t):
        # takeoff: smooth climb from z=0 to z=h
        s, sd, sdd = _smoothstep(t, 0.0, self.t_to)
        pos = np.array([0.0, 0.0, self.h * s])
        vel = np.array([0.0, 0.0, self.h * sd])
        acc = np.array([0.0, 0.0, self.h * sdd])
        yaw, yaw_rate = 0.0, 0.0

        tm = t - self.t_start
        if tm > 0:
            if self.kind == "step":
                # a 0.5 m step in x (no smoothing): tests the raw response
                pos[0] += 0.5
            elif self.kind == "circle":
                r, w = 0.5, 2 * np.pi / 5.0
                a, ad, add = _smoothstep(tm, 0.0, 2.0)  # fade the radius in
                x, xd, xdd = r * np.sin(w * tm), r * w * np.cos(w * tm), -r * w**2 * np.sin(w * tm)
                y, yd, ydd = r * (1 - np.cos(w * tm)), r * w * np.sin(w * tm), r * w**2 * np.cos(w * tm)
                pos += [a * x, a * y, 0.0]
                vel += [ad * x + a * xd, ad * y + a * yd, 0.0]
                acc += [add * x + 2 * ad * xd + a * xdd, add * y + 2 * ad * yd + a * ydd, 0.0]
            elif self.kind == "figure8":
                A, w = 0.6, 2 * np.pi / 8.0
                a, ad, add = _smoothstep(tm, 0.0, 2.0)  # fade the amplitude in
                x, xd, xdd = A * np.sin(w * tm), A * w * np.cos(w * tm), -A * w**2 * np.sin(w * tm)
                y, yd, ydd = (A / 2) * np.sin(2 * w * tm), A * w * np.cos(2 * w * tm), -2 * A * w**2 * np.sin(2 * w * tm)
                pos += [a * x, a * y, 0.0]
                vel += [ad * x + a * xd, ad * y + a * yd, 0.0]
                acc += [add * x + 2 * ad * xd + a * xdd, add * y + 2 * ad * yd + a * ydd, 0.0]
            elif self.kind == "hover":
                pass
            else:
                raise ValueError(f"unknown trajectory: {self.kind}")
        return RefPoint(pos, vel, acc, yaw, yaw_rate)
