#!/usr/bin/env python3
"""
3D Kinodynamic RRT* Trajectory Planner for Crazyflie 2.1
========================================================
Samples in 6D state space [p, v] with double-integrator analytical steering,
dynamic feasibility limits (v_max, a_max), RRT* neighbor rewiring, and
line-of-sight pruning. Includes an optional OMPL control-space wrapper.
"""

import os
import sys
import numpy as np

CURR_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.append(CURR_DIR)

from kinodynamic_planner import CylinderObstacle, BoxObstacle


class KinodynamicRRTStar:
    """Sampling-based 3D Kinodynamic RRT* planner compatible with MinimumSnapTrajectory."""

    def __init__(
        self,
        obstacles: list,
        drone_radius: float = 0.13,
        v_max: float = 1.2,
        a_max: float = 2.0,
        dt: float = 0.36,
        bounds: tuple = None,
        goal_bias: float = 0.18,
        rewire_radius: float = 0.90,
        seed: int = 42,
    ):
        self.obstacles = obstacles
        self.drone_radius = float(drone_radius)
        self.v_max = max(float(v_max), 0.5)
        self.a_max = float(a_max)
        self.dt = float(dt)
        self.bounds = bounds
        self.goal_bias = float(goal_bias)
        self.rewire_radius = float(rewire_radius)
        self.rng = np.random.default_rng(seed)

    def _infer_bounds(self, start_p: np.ndarray, goal_p: np.ndarray) -> tuple:
        if self.bounds is not None:
            return self.bounds
        pts = [start_p, goal_p]
        for obs in self.obstacles:
            if isinstance(obs, CylinderObstacle):
                pts.append(np.array([obs.x - obs.radius, obs.y - obs.radius, obs.z_min]))
                pts.append(np.array([obs.x + obs.radius, obs.y + obs.radius, obs.z_max]))
            elif isinstance(obs, BoxObstacle):
                pts.append(obs.min_pt)
                pts.append(obs.max_pt)
        arr = np.array(pts)
        lo = np.min(arr, axis=0) - 0.55
        hi = np.max(arr, axis=0) + 0.55
        lo[2] = max(0.10, lo[2])
        hi[2] = min(1.85, max(hi[2], 1.40))
        return ((lo[0], hi[0]), (lo[1], hi[1]), (lo[2], hi[2]))

    def is_state_free(self, pos: np.ndarray) -> bool:
        if pos[2] < 0.10 or pos[2] > 1.85:
            return False
        for obs in self.obstacles:
            if obs.distance_to_point(pos) <= self.drone_radius:
                return False
        return True

    def is_segment_free(self, p0: np.ndarray, p1: np.ndarray, step_size: float = 0.03) -> bool:
        dist = float(np.linalg.norm(p1 - p0))
        n_steps = max(int(np.ceil(dist / step_size)), 2)
        for i in range(n_steps + 1):
            p = p0 + (i / n_steps) * (p1 - p0)
            if not self.is_state_free(p):
                return False
        return True

    def _steer(self, p0: np.ndarray, v0: np.ndarray, p_target: np.ndarray, v_target: np.ndarray):
        """Analytical PD-guided acceleration steering clamped to (v_max, a_max)."""
        kp = 2.0 / (self.dt ** 2)
        kv = 2.0 / self.dt
        u = kp * (p_target - p0 - v0 * self.dt) + kv * (v_target - v0)
        u_norm = float(np.linalg.norm(u))
        if u_norm > self.a_max:
            u = (u / u_norm) * self.a_max

        v1 = v0 + u * self.dt
        v1_norm = float(np.linalg.norm(v1))
        if v1_norm > self.v_max:
            v1 = (v1 / v1_norm) * self.v_max
            u = (v1 - v0) / self.dt

        p1 = p0 + v0 * self.dt + 0.5 * u * (self.dt ** 2)
        step_cost = (0.25 * float(np.dot(u, u)) + 1.0) * self.dt
        return p1, v1, u, step_cost

    def _is_rollout_free(self, p0: np.ndarray, v0: np.ndarray, u: np.ndarray, substeps: int = 6) -> bool:
        for i in range(1, substeps + 1):
            t = (i / substeps) * self.dt
            p = p0 + v0 * t + 0.5 * u * (t ** 2)
            if not self.is_state_free(p):
                return False
        return True

    def _prune_waypoints(self, pts: list) -> np.ndarray:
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
    def _regularize_waypoints(wps: np.ndarray, max_step: float = 0.44) -> np.ndarray:
        out = [wps[0]]
        for i in range(len(wps) - 1):
            seg = wps[i + 1] - wps[i]
            dist = float(np.linalg.norm(seg))
            n_sub = max(int(np.ceil(dist / max_step)), 1)
            for j in range(1, n_sub + 1):
                out.append(wps[i] + (j / n_sub) * seg)
        return np.array(out, dtype=float)

    def plan(self, start_p: np.ndarray, goal_p: np.ndarray, max_iter: int = 6000) -> np.ndarray:
        start_p = np.asarray(start_p, dtype=float)
        goal_p = np.asarray(goal_p, dtype=float)
        start_v = np.zeros(3)

        if not self.is_state_free(start_p) or not self.is_state_free(goal_p):
            raise ValueError("Start or Goal is inside an obstacle or out of bounds.")

        if self.is_segment_free(start_p, goal_p):
            return self._regularize_waypoints(np.array([start_p, goal_p], dtype=float))

        (xmin, xmax), (ymin, ymax), (zmin, zmax) = self._infer_bounds(start_p, goal_p)

        positions = [start_p]
        velocities = [start_v]
        parents = [-1]
        costs = [0.0]

        best_goal_idx = None
        best_goal_cost = np.inf

        for it in range(max_iter):
            if self.rng.random() < self.goal_bias:
                p_rand = goal_p.copy()
                v_rand = np.zeros(3)
            else:
                p_rand = np.array([
                    self.rng.uniform(xmin, xmax),
                    self.rng.uniform(ymin, ymax),
                    self.rng.uniform(zmin, zmax),
                ])
                v_dir = self.rng.normal(0.0, 1.0, size=3)
                v_norm = float(np.linalg.norm(v_dir))
                v_rand = (v_dir / max(v_norm, 1e-6)) * self.rng.uniform(0.0, 0.7 * self.v_max)

            pos_arr = np.asarray(positions)
            vel_arr = np.asarray(velocities)
            dists = np.linalg.norm(pos_arr - p_rand, axis=1) + 0.25 * np.linalg.norm(vel_arr - v_rand, axis=1)
            nearest_idx = int(np.argmin(dists))

            p_new, v_new, u_new, step_cost = self._steer(
                positions[nearest_idx], velocities[nearest_idx], p_rand, v_rand
            )
            if not self._is_rollout_free(positions[nearest_idx], velocities[nearest_idx], u_new):
                continue

            new_idx = len(positions)
            best_parent = nearest_idx
            best_cost = costs[nearest_idx] + step_cost

            near_mask = np.linalg.norm(pos_arr - p_new, axis=1) <= self.rewire_radius
            near_indices = np.where(near_mask)[0]
            for idx in near_indices:
                p_try, v_try, u_try, c_try = self._steer(positions[idx], velocities[idx], p_new, v_new)
                if np.linalg.norm(p_try - p_new) < 0.08 and np.linalg.norm(v_try - v_new) < 0.25:
                    if costs[idx] + c_try < best_cost and self._is_rollout_free(positions[idx], velocities[idx], u_try):
                        best_parent = int(idx)
                        best_cost = costs[idx] + c_try

            positions.append(p_new)
            velocities.append(v_new)
            parents.append(best_parent)
            costs.append(best_cost)

            for idx in near_indices:
                if idx == best_parent or idx == 0:
                    continue
                p_rw, v_rw, u_rw, c_rw = self._steer(p_new, v_new, positions[idx], velocities[idx])
                if np.linalg.norm(p_rw - positions[idx]) < 0.08 and np.linalg.norm(v_rw - velocities[idx]) < 0.25:
                    if best_cost + c_rw < costs[idx] and self._is_rollout_free(p_new, v_new, u_rw):
                        parents[idx] = new_idx
                        costs[idx] = best_cost + c_rw

            dist_to_goal = float(np.linalg.norm(p_new - goal_p))
            if dist_to_goal <= 0.30 and self.is_segment_free(p_new, goal_p):
                total_c = best_cost + dist_to_goal / self.v_max
                if total_c < best_goal_cost:
                    best_goal_cost = total_c
                    best_goal_idx = new_idx
                if it > 650:
                    break

        if best_goal_idx is None:
            raise RuntimeError("Kinodynamic RRT* could not find a collision-free path.")

        raw_pts = [goal_p.copy()]
        curr = best_goal_idx
        while curr != -1:
            raw_pts.append(positions[curr].copy())
            curr = parents[curr]
        raw_pts.reverse()
        raw_pts[0] = start_p.copy()

        waypoints = [raw_pts[0]]
        for pt in raw_pts[1:-1]:
            if np.linalg.norm(pt - waypoints[-1]) >= 0.22:
                waypoints.append(pt)
        if np.linalg.norm(goal_p - waypoints[-1]) < 0.15 and len(waypoints) > 1:
            waypoints[-1] = goal_p.copy()
        else:
            waypoints.append(goal_p.copy())

        pruned = self._prune_waypoints(waypoints)
        return self._regularize_waypoints(pruned)


class OMPLKinodynamicPlanner(KinodynamicRRTStar):
    """
    Optional OMPL (Open Motion Planning Library) control-space planner adapter.
    Uses ompl.control.RRT when installed on the lab workstation, and falls back
    seamlessly to native KinodynamicRRTStar otherwise.
    """

    def __init__(self, obstacles: list, drone_radius: float = 0.13, v_max: float = 1.2, a_max: float = 2.0, **kwargs):
        super().__init__(obstacles, drone_radius=drone_radius, v_max=v_max, a_max=a_max, **kwargs)
        try:
            from ompl import base as ob
            from ompl import control as oc
            self._ob = ob
            self._oc = oc
            self.ompl_available = True
        except ImportError:
            self.ompl_available = False

    def plan(self, start_p: np.ndarray, goal_p: np.ndarray, solve_time_s: float = 1.0) -> np.ndarray:
        if not self.ompl_available:
            return super().plan(start_p, goal_p)

        ob, oc = self._ob, self._oc
        start_p = np.asarray(start_p, dtype=float)
        goal_p = np.asarray(goal_p, dtype=float)
        (xmin, xmax), (ymin, ymax), (zmin, zmax) = self._infer_bounds(start_p, goal_p)

        space = ob.RealVectorStateSpace(6)
        bounds = ob.RealVectorBounds(6)
        for i, (lo, hi) in enumerate([(xmin, xmax), (ymin, ymax), (zmin, zmax)]):
            bounds.setLow(i, float(lo))
            bounds.setHigh(i, float(hi))
        for i in range(3, 6):
            bounds.setLow(i, float(-self.v_max))
            bounds.setHigh(i, float(self.v_max))
        space.setBounds(bounds)

        cspace = oc.RealVectorControlSpace(space, 3)
        cbounds = ob.RealVectorBounds(3)
        for i in range(3):
            cbounds.setLow(i, float(-self.a_max))
            cbounds.setHigh(i, float(self.a_max))
        cspace.setBounds(cbounds)

        si = oc.SpaceInformation(space, cspace)
        si.setStateValidityChecker(ob.StateValidityCheckerFn(
            lambda st: self.is_state_free(np.array([st[0], st[1], st[2]]))
        ))

        def propagate(state, control, duration, result):
            for i in range(3):
                p0, v0, u = state[i], state[i + 3], control[i]
                result[i] = p0 + v0 * duration + 0.5 * u * (duration ** 2)
                result[i + 3] = np.clip(v0 + u * duration, -self.v_max, self.v_max)

        si.setStatePropagator(oc.StatePropagatorFn(propagate))
        si.setPropagationStepSize(0.15)
        si.setup()

        pdef = ob.ProblemDefinition(si)
        s_start, s_goal = ob.State(space), ob.State(space)
        for i in range(3):
            s_start()[i], s_start()[i + 3] = float(start_p[i]), 0.0
            s_goal()[i], s_goal()[i + 3] = float(goal_p[i]), 0.0
        pdef.setStartAndGoalStates(s_start, s_goal, 0.25)

        planner = oc.RRT(si)
        planner.setProblemDefinition(pdef)
        planner.setup()

        if planner.solve(solve_time_s):
            path = pdef.getSolutionPath().asGeometric()
            pts = [np.array([path.getState(i)[0], path.getState(i)[1], path.getState(i)[2]]) for i in range(path.getStateCount())]
            pts[0], pts[-1] = start_p.copy(), goal_p.copy()
            return self._regularize_waypoints(self._prune_waypoints(pts))
        raise RuntimeError("OMPL RRT did not converge within time budget.")


import heapq as _heapq

def _find_doorway_subgoals(obs_list, start_enu, goal_enu, clearance=0.10, res=0.10):
    """Computes a clearance-weighted 2D A* centerline to thread RRT* through narrow doorways."""
    z_fly = float(np.clip(0.5 * (start_enu[2] + goal_enu[2]), 0.45, 1.50))
    xs = [float(start_enu[0]), float(goal_enu[0])]
    ys = [float(start_enu[1]), float(goal_enu[1])]
    for o in obs_list:
        if hasattr(o, "center") and hasattr(o, "half"):
            xs.extend([float(o.center[0] - o.half[0]), float(o.center[0] + o.half[0])])
            ys.extend([float(o.center[1] - o.half[1]), float(o.center[1] + o.half[1])])
    lo_x, hi_x = min(xs) - 0.4, max(xs) + 0.4
    lo_y, hi_y = min(ys) - 0.4, max(ys) + 0.4

    nx = int(np.ceil((hi_x - lo_x) / res)) + 1
    ny = int(np.ceil((hi_y - lo_y) / res)) + 1
    grid = np.zeros((nx, ny), dtype=bool)
    clr_map = np.full((nx, ny), 99.0, dtype=float)

    for ix in range(nx):
        px = lo_x + ix * res
        for iy in range(ny):
            py = lo_y + iy * res
            p3 = np.array([px, py, z_fly])
            d = min((o.distance_to_point(p3) for o in obs_list), default=99.0)
            clr_map[ix, iy] = d
            if d < clearance:
                grid[ix, iy] = True

    def to_idx(xy):
        return (int(np.clip(round((xy[0] - lo_x) / res), 0, nx - 1)),
                int(np.clip(round((xy[1] - lo_y) / res), 0, ny - 1)))

    s_idx = to_idx(start_enu[:2])
    g_idx = to_idx(goal_enu[:2])
    grid[s_idx] = False
    grid[g_idx] = False

    pq = [(np.hypot(g_idx[0] - s_idx[0], g_idx[1] - s_idx[1]), 0.0, s_idx)]
    came = {}
    cost = {s_idx: 0.0}
    nbrs = [(-1,0,1.0),(1,0,1.0),(0,-1,1.0),(0,1,1.0),(-1,-1,1.414),(-1,1,1.414),(1,-1,1.414),(1,1,1.414)]

    while pq:
        _, g_c, cur = _heapq.heappop(pq)
        if cur == g_idx:
            cells = []
            while cur in came:
                cells.append(cur)
                cur = came[cur]
            cells.append(s_idx)
            cells = cells[::-1]

            subgoals = [np.asarray(start_enu, dtype=float)]
            acc_dist = 0.0
            for k in range(1, len(cells)):
                p_prev = np.array([lo_x + cells[k-1][0]*res, lo_y + cells[k-1][1]*res])
                p_curr = np.array([lo_x + cells[k][0]*res, lo_y + cells[k][1]*res])
                acc_dist += float(np.linalg.norm(p_curr - p_prev))
                if acc_dist >= 1.75 and np.linalg.norm(p_curr - goal_enu[:2]) > 1.00:
                    subgoals.append(np.array([p_curr[0], p_curr[1], z_fly]))
                    acc_dist = 0.0
            subgoals.append(np.asarray(goal_enu, dtype=float))
            return subgoals

        if g_c > cost.get(cur, 1e18):
            continue
        for dx, dy, w in nbrs:
            nx_i, ny_i = cur[0] + dx, cur[1] + dy
            if 0 <= nx_i < nx and 0 <= ny_i < ny and not grid[nx_i, ny_i]:
                wall_pen = max(0.0, 0.35 - clr_map[nx_i, ny_i]) * 2.5
                nc = g_c + w + wall_pen
                if nc < cost.get((nx_i, ny_i), 1e18):
                    cost[(nx_i, ny_i)] = nc
                    came[(nx_i, ny_i)] = cur
                    h = np.hypot(g_idx[0] - nx_i, g_idx[1] - ny_i)
                    _heapq.heappush(pq, (nc + h, nc, (nx_i, ny_i)))
    return None

_orig_rrt_plan = KinodynamicRRTStar.plan

def _guided_rrt_plan(self, start, goal, max_iter=5000):
    try:
        return _orig_rrt_plan(self, start, goal, max_iter=min(max_iter, 2500))
    except Exception:
        obs_list = getattr(self, "obstacles", getattr(self, "obs", []))
        rad = float(getattr(self, "drone_radius", 0.10))
        subgoals = _find_doorway_subgoals(obs_list, start, goal, clearance=max(0.08, rad * 0.95), res=0.10)
        if not subgoals or len(subgoals) <= 2:
            return _orig_rrt_plan(self, start, goal, max_iter=max_iter)
        stitched = []
        for idx in range(len(subgoals) - 1):
            seg = _orig_rrt_plan(self, subgoals[idx], subgoals[idx + 1], max_iter=2500)
            if idx > 0 and len(seg) > 1:
                seg = seg[1:]
            stitched.extend(seg)
        return np.asarray(stitched, dtype=float)

KinodynamicRRTStar.plan = _guided_rrt_plan
