#!/usr/bin/env python3
"""
3D Kinodynamic A* Path Planner for Crazyflie 2.1 Brushless
==========================================================
Supports finite 3D obstacles in any orientation (vertical pillars,
horizontal bars/gates, and finite boxes) in ENU coordinates [m],
with isotropic primitives, line-of-sight pruning, and segment regularization.
"""

import heapq
import numpy as np


class FiniteCylinderObstacle:
    """Finite 3D cylinder/beam between endpoints p1 and p2 with radius [m]."""

    def __init__(self, p1, p2, radius: float):
        self.p1 = np.asarray(p1, dtype=float)
        self.p2 = np.asarray(p2, dtype=float)
        self.radius = float(radius)
        self._seg = self.p2 - self.p1
        self._seg_len_sq = float(np.dot(self._seg, self._seg))

    def distance_to_point(self, p: np.ndarray) -> float:
        if self._seg_len_sq < 1e-12:
            return float(np.linalg.norm(p - self.p1)) - self.radius
        t = np.clip(np.dot(p - self.p1, self._seg) / self._seg_len_sq, 0.0, 1.0)
        closest = self.p1 + t * self._seg
        return float(np.linalg.norm(p - closest)) - self.radius


class CylinderObstacle(FiniteCylinderObstacle):
    """Finite vertical cylinder convenience class (x, y, z_min, z_max, radius)."""

    def __init__(self, x: float, y: float, z_min: float, z_max: float, radius: float):
        self.x = float(x)
        self.y = float(y)
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        super().__init__([self.x, self.y, self.z_min], [self.x, self.y, self.z_max], radius)


class BoxObstacle:
    """Finite 3D axis-aligned box defined by center [x,y,z] and size [dx,dy,dz]."""

    def __init__(self, center, size):
        self.center = np.asarray(center, dtype=float)
        self.size = np.asarray(size, dtype=float)
        half = self.size / 2.0
        self.min_pt = self.center - half
        self.max_pt = self.center + half

    def distance_to_point(self, p: np.ndarray) -> float:
        clamped = np.clip(p, self.min_pt, self.max_pt)
        return float(np.linalg.norm(p - clamped))


class KinodynamicAStar:
    """3D Kinodynamic A* planner generating dynamically feasible, well-conditioned waypoints."""

    def __init__(
        self,
        obstacles: list,
        drone_radius: float = 0.12,
        v_max: float = 1.2,
        a_max: float = 2.0,
        dt: float = 0.45,
    ):
        self.obstacles = obstacles
        self.drone_radius = float(drone_radius)
        self.v_max = max(float(v_max), 0.5)
        self.dt = float(dt)

        a_eff = min(float(a_max), 0.85 * self.v_max / self.dt)
        self.a_max = a_eff

        self.primitives = []
        for dx in [-1.0, 0.0, 1.0]:
            for dy in [-1.0, 0.0, 1.0]:
                for dz in [-0.7, 0.0, 0.7]:
                    vec = np.array([dx, dy, dz], dtype=float)
                    norm = np.linalg.norm(vec)
                    if norm > 1e-9:
                        vec = (vec / norm) * a_eff
                    self.primitives.append(vec)

    def is_state_free(self, pos: np.ndarray) -> bool:
        """Checks workspace bounds and 3D clearance from all finite obstacles."""
        if pos[2] < 0.05 or pos[2] > 2.5:
            return False
        for obs in self.obstacles:
            if obs.distance_to_point(pos) <= self.drone_radius:
                return False
        return True

    def is_segment_free(self, p0: np.ndarray, p1: np.ndarray, step_size: float = 0.04) -> bool:
        """Checks if a straight line segment between p0 and p1 is completely collision-free."""
        dist = float(np.linalg.norm(p1 - p0))
        n_steps = max(int(np.ceil(dist / step_size)), 2)
        for i in range(n_steps + 1):
            p = p0 + (i / n_steps) * (p1 - p0)
            if not self.is_state_free(p):
                return False
        return True

    def _is_primitive_free(self, p0: np.ndarray, v0: np.ndarray, u: np.ndarray, substeps: int = 5) -> bool:
        for i in range(1, substeps + 1):
            t = (i / substeps) * self.dt
            p = p0 + v0 * t + 0.5 * u * (t ** 2)
            if not self.is_state_free(p):
                return False
        return True

    def _heuristic(self, p: np.ndarray, v: np.ndarray, goal_p: np.ndarray) -> float:
        dist = np.linalg.norm(goal_p - p)
        return (dist / self.v_max) + 0.1 * np.linalg.norm(v)

    @staticmethod
    def _state_key(p: np.ndarray, v: np.ndarray):
        pk = tuple(np.round(p / 0.15).astype(int))
        vk = tuple(np.round(v / 0.45).astype(int))
        return pk + vk

    def _prune_waypoints(self, pts: list) -> np.ndarray:
        """Removes unnecessary intermediate turns when direct line-of-sight is free."""
        if len(pts) <= 2:
            return np.array(pts, dtype=float)
        pruned = [pts[0]]
        idx = 0
        while idx < len(pts) - 1:
            next_idx = len(pts) - 1
            while next_idx > idx + 1:
                if self.is_segment_free(pts[idx], pts[next_idx]):
                    break
                next_idx -= 1
            pruned.append(pts[next_idx])
            idx = next_idx
        return np.array(pruned, dtype=float)

    @staticmethod
    def _regularize_waypoints(wps: np.ndarray, max_step: float = 0.45) -> np.ndarray:
        """Subdivides long segments so Minimum-Snap polynomial segments stay balanced without overshoot."""
        out = [wps[0]]
        for i in range(len(wps) - 1):
            seg = wps[i + 1] - wps[i]
            dist = float(np.linalg.norm(seg))
            n_sub = max(int(np.ceil(dist / max_step)), 1)
            for j in range(1, n_sub + 1):
                out.append(wps[i] + (j / n_sub) * seg)
        return np.array(out, dtype=float)

    def plan(self, start_p: np.ndarray, goal_p: np.ndarray, max_iter: int = 5000) -> np.ndarray:
        """Returns a collision-free, dynamically feasible array of 3D waypoints (ENU)."""
        start_p = np.asarray(start_p, dtype=float)
        goal_p = np.asarray(goal_p, dtype=float)
        start_v = np.zeros(3)

        if not self.is_state_free(start_p) or not self.is_state_free(goal_p):
            raise ValueError("Start or Goal position is inside an obstacle or out of bounds.")

        if self.is_segment_free(start_p, goal_p):
            return self._regularize_waypoints(np.array([start_p, goal_p], dtype=float))

        open_heap = []
        counter = 0
        g_scores = {self._state_key(start_p, start_v): 0.0}
        heapq.heappush(open_heap, (2.0 * self._heuristic(start_p, start_v, goal_p), counter, start_p, start_v, None))

        best_node = None
        for _ in range(max_iter):
            if not open_heap:
                break
            _, _, p, v, parent = heapq.heappop(open_heap)

            if np.linalg.norm(p - goal_p) <= 0.20:
                best_node = (p, v, parent)
                break

            curr_g = g_scores.get(self._state_key(p, v), np.inf)

            to_goal = goal_p - p
            dist_g = np.linalg.norm(to_goal)
            local_prims = self.primitives
            if dist_g > 1e-6:
                local_prims = self.primitives + [(to_goal / dist_g) * self.a_max]

            for u in local_prims:
                v_next = v + u * self.dt
                if np.linalg.norm(v_next) > self.v_max:
                    continue
                p_next = p + v * self.dt + 0.5 * u * (self.dt ** 2)
                if not self._is_primitive_free(p, v, u):
                    continue

                step_cost = (0.25 * np.dot(u, u) + 1.0) * self.dt
                tentative_g = curr_g + step_cost
                next_key = self._state_key(p_next, v_next)

                if tentative_g < g_scores.get(next_key, np.inf):
                    g_scores[next_key] = tentative_g
                    f_next = tentative_g + 2.0 * self._heuristic(p_next, v_next, goal_p)
                    counter += 1
                    heapq.heappush(open_heap, (f_next, counter, p_next, v_next, (p, v, parent)))

        if best_node is None:
            raise RuntimeError("Kinodynamic A* could not find a collision-free path.")

        raw_pts = [goal_p.copy()]
        curr = best_node
        while curr is not None:
            p, _, parent = curr
            raw_pts.append(p.copy())
            curr = parent
        raw_pts.reverse()
        raw_pts[0] = start_p.copy()

        waypoints = [raw_pts[0]]
        for pt in raw_pts[1:-1]:
            if np.linalg.norm(pt - waypoints[-1]) >= 0.25:
                waypoints.append(pt)
        if np.linalg.norm(goal_p - waypoints[-1]) < 0.15 and len(waypoints) > 1:
            waypoints[-1] = goal_p.copy()
        else:
            waypoints.append(goal_p.copy())

        pruned = self._prune_waypoints(waypoints)
        return self._regularize_waypoints(pruned)