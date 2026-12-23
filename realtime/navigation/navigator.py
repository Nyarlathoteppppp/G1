"""Goal handling, global planning, exploration and the velocity command.

Frames: goals and the global plan live in the map frame, everything that steers the robot lives in the
odometry frame. The two are joined by T_map_odom, so a loop closure bends the global plan but never makes
the local planner jump.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from realtime import _core
from realtime.geometry import inv, transform, wrap, yaw_of
from realtime.mapping.global_grid import FREE, OBSTACLE, GlobalGrid, fill_pinholes

from .reanchor import ReanchorConfig, Reanchored, StampedPath, reanchor


class Mode(str, Enum):
    IDLE = "idle"
    GOTO = "goto"
    EXPLORE = "explore"
    ARRIVED = "arrived"
    WAITING = "waiting"      # path blocked, probably by something that moves
    RECOVERY = "recovery"
    FAILED = "failed"


@dataclass
class NavigatorConfig:
    max_speed: float = 0.5
    max_yaw_rate: float = 0.6
    goal_radius: float = 0.30          # [m]
    goal_yaw_tolerance: float = 0.20   # [rad]
    reaction: float = 0.35             # controller lag used for the stopping distance [s]
    decel: float = 0.8                 # [m/s^2]
    stop_margin: float = 0.45          # distance from the body centre at which it must stand still; the hands reach 0.39 [m]
    creep_speed: float = 0.22          # a walking robot does not follow much smaller commands [m/s]
    replan_period: float = 0.5         # global plan [s]
    path_switch: float = 0.12          # relative gain needed to leave the current route
    wait_time: float = 2.0             # patience before recovery [s]
    recovery_turn: float = 0.5         # [rad/s]
    max_recoveries: int = 4
    frontier_min_cells: int = 8
    frontier_gain: float = 0.35        # value of one metre of frontier in metres of travel
    frontier_semantic: float = 6.0     # travel a full semantic score is worth [m]
    frontier_switch: float = 2.0       # improvement needed to abandon the current frontier [m]
    grid: _core.GridPlannerConfig = field(default_factory=_core.GridPlannerConfig)
    local: _core.LocalPlannerConfig = field(default_factory=_core.LocalPlannerConfig)
    reanchor: ReanchorConfig = field(default_factory=ReanchorConfig)


@dataclass
class Goal:
    id: int
    position: np.ndarray | None        # map frame, None = still unknown (exploration)
    yaw: float | None = None
    label: str = ""


@dataclass
class NavOutput:
    command: np.ndarray                # vx vy wz
    mode: Mode
    speed_limit: float = 0.0
    free_distance: float = 0.0
    observation_age: float = 0.0
    global_path: np.ndarray | None = None      # map frame
    local_path: np.ndarray | None = None       # odometry frame, x y yaw
    prior: Reanchored | None = None
    clearance: float = 0.0
    note: str = ""


class Navigator:
    def __init__(self, config: NavigatorConfig | None = None):
        self.cfg = config or NavigatorConfig()
        self.cfg.local.max_vx = self.cfg.max_speed
        self.cfg.local.max_wz = self.cfg.max_yaw_rate
        self.goal: Goal | None = None
        self.mode = Mode.IDLE
        self._goal_count = 0
        self._path: np.ndarray | None = None
        self._last_plan = -1e9
        self._blocked_since: float | None = None
        self._recovery: tuple[float, float] | None = None
        self._recoveries = 0
        self._frontier: np.ndarray | None = None
        self._visited: list[np.ndarray] = []
        self.frontiers: list = []
        self.semantic_score = None      # optional callable: map positions (N, 2) -> scores in [0, 1]
        self.stats: dict[str, float] = {}
        self._progress = (np.inf, 0.0)

    # ---- goals --------------------------------------------------------------------------------
    def go_to(self, position, yaw: float | None = None, label: str = "") -> Goal:
        return self._set(Goal(self._next(), np.asarray(position, float)[:2], yaw, label), Mode.GOTO)

    def explore(self, label: str = "") -> Goal:
        return self._set(Goal(self._next(), None, None, label), Mode.EXPLORE)

    def resolve(self, goal_id: int, position, yaw: float | None = None) -> bool:
        """Turns a running search into a metric goal. Late answers for an older goal are ignored."""
        if self.goal is None or self.goal.id != goal_id:
            return False
        self._set(Goal(goal_id, np.asarray(position, float)[:2], yaw, self.goal.label), Mode.GOTO)
        return True

    def cancel(self) -> None:
        self.goal, self.mode, self._path = None, Mode.IDLE, None

    def _next(self) -> int:
        self._goal_count += 1
        return self._goal_count

    def _set(self, g: Goal, mode: Mode) -> Goal:
        self.goal, self.mode, self._path = g, mode, None
        self._last_plan, self._blocked_since, self._recovery, self._recoveries = -1e9, None, None, 0
        self._frontier, self._visited = None, []
        self._progress = (np.inf, 0.0)
        return g

    # ---- global level -------------------------------------------------------------------------
    def plan_global(self, now: float, grid: GlobalGrid, local: _core.LocalMap, T_odom_imu: np.ndarray, T_map_odom: np.ndarray,
                    start: np.ndarray) -> None:
        """Runs at about 1-2 Hz, may take tens of ms, never blocks the command loop when run in its own thread.
        `start` is the robot position in the map."""
        if self.goal is None or self.mode in (Mode.IDLE, Mode.ARRIVED, Mode.FAILED) or now - self._last_plan < self.cfg.replan_period:
            return
        self._last_plan = now
        c = self.cfg
        live = grid.make_patch(-1, local, T_odom_imu, compress=False)
        state, esdf, origin = grid.snapshot(live, T_map_odom, [] if self.goal.position is None else [self.goal.position])
        g = _core.Grid(state, esdf, grid.cell, origin)
        start = np.asarray(start, float)
        if self.goal.position is None:
            target = self._choose_frontier(g, start, grid)
            if target is None:
                self.mode, self._path = Mode.FAILED, None
                return
        else:
            target = self.goal.position
        r = _core.plan_path(g, start, target, self.cfg.grid, 1.0)
        self.stats.update(plan_ms=r.ms, expanded=r.expanded, cells=state.size)
        new = np.asarray(r.path) if r.ok else None
        if new is not None and self._path is not None and np.linalg.norm(self._path[-1] - new[-1]) < 0.5:
            # Two routes of nearly equal cost must not alternate: keep the old one unless the new one is clearly better.
            old = remaining_path(self._path, start)
            if old is not None and path_cost(old, state, esdf, origin, grid.cell, c) * (1 - c.path_switch) <= path_cost(new, state, esdf, origin, grid.cell, c):
                new = old
        self._path = new
        if not r.ok and self.goal.position is None:
            self._visited.append(target)  # this frontier cannot be reached after all
            self._frontier = None

    def _choose_frontier(self, g, start, grid) -> np.ndarray | None:
        c = self.cfg
        self.frontiers = _core.find_frontiers(g, start, c.grid, c.frontier_min_cells)
        fs = [f for f in self.frontiers if all(np.linalg.norm(f.point - v) > 0.8 for v in self._visited)]
        if self._frontier is not None and np.linalg.norm(self._frontier - start) < 0.7:
            self._visited.append(self._frontier)
            self._frontier = None
            fs = [f for f in fs if np.linalg.norm(f.point - self._visited[-1]) > 0.8]
        if not fs:
            return None
        pts = np.array([f.point for f in fs])
        value = -np.array([f.cost for f in fs]) + c.frontier_gain * np.minimum([f.cells * grid.cell for f in fs], 4.0) * 4
        if self.semantic_score is not None:
            value = value + c.frontier_semantic * np.asarray(self.semantic_score(np.array([f.centroid for f in fs])))
        k = int(np.argmax(value))
        if self._frontier is not None:
            d = np.linalg.norm(pts - self._frontier, axis=1)
            j = int(np.argmin(d))
            if d[j] < 1.2 and value[k] - value[j] < c.frontier_switch:
                k = j  # avoid oscillating between frontiers of similar value
        self._frontier = pts[k]
        return pts[k]

    # ---- command ------------------------------------------------------------------------------
    def step(self, now: float, local: _core.LocalMap, T_odom_body: np.ndarray, velocity: np.ndarray, T_map_odom: np.ndarray,
             observation_age: float, prediction: StampedPath | None = None) -> NavOutput:
        """One control period. `T_odom_body` is the pose predicted for the moment the command takes effect,
        `observation_age` the age of the newest obstacle information at that moment."""
        c = self.cfg
        zero = np.zeros(3)
        if self.goal is None or self.mode in (Mode.IDLE, Mode.ARRIVED, Mode.FAILED):
            return NavOutput(zero, self.mode, observation_age=observation_age)
        yaw = yaw_of(T_odom_body)
        pose = np.array([*T_odom_body[:2, 3], yaw])
        T_odom_map = inv(T_map_odom)

        goal_distance, goal_yaw = np.inf, np.nan
        if self.goal.position is not None:
            gp = transform(T_odom_map, np.array([[*self.goal.position, 0.0]]))[0, :2]
            goal_distance = float(np.linalg.norm(gp - pose[:2]))
            if self.goal.yaw is not None:
                goal_yaw = float(wrap(self.goal.yaw + yaw_of(T_odom_map)))
            if goal_distance < c.goal_radius:
                err = 0.0 if self.goal.yaw is None else float(wrap(goal_yaw - yaw))
                if abs(err) < c.goal_yaw_tolerance:
                    self.mode = Mode.ARRIVED
                    return NavOutput(zero, self.mode, observation_age=observation_age, global_path=self._path)
                w = np.clip(1.2 * err, -c.max_yaw_rate, c.max_yaw_rate)
                w = np.sign(w) * max(abs(w), 0.25)
                return NavOutput(np.array([0.0, 0.0, w]), self.mode, observation_age=observation_age, note="final turn")

        state = fill_pinholes(local.state)
        esdf = local.esdf
        cell, origin = local.config.cell, np.asarray(local.grid_origin)
        grid = _core.Grid(state, esdf, cell, origin)

        if self._path is None or len(self._path) < 2:
            return self._no_plan(now, observation_age, "no global path")
        path = transform(T_odom_map, np.column_stack([self._path, np.zeros(len(self._path))]))[:, :2]
        sources, cost = self._local_sources(path, pose[:2], origin, state.shape, cell)
        if sources is None:
            return self._no_plan(now, observation_age, "path leaves the local map behind")
        field_ = _core.cost_to_go(grid, sources, cost, c.grid)

        def clearance_at(p):
            ij = np.floor((p - origin) / cell).astype(int)
            ok = (ij >= 0).all(1) & (ij[:, 0] < state.shape[1]) & (ij[:, 1] < state.shape[0])
            out = np.zeros(len(p))
            out[ok] = esdf[ij[ok, 1], ij[ok, 0]]
            return out

        prior = reanchor(prediction, now, pose[:2], self.goal.id, clearance_at, c.reanchor)
        free = self._free_distance(state, esdf, origin, cell, pose, velocity)
        limit = min(c.max_speed, _core.safe_speed(free, observation_age, c.reaction, c.decel, c.stop_margin))
        if goal_distance < 1.0 and self.goal.position is not None:
            limit = min(limit, max(c.creep_speed, 0.6 * goal_distance))
        limit = max(limit, 0.0)
        moving = [_core.MovingDisc(t.position + t.velocity * max(0.0, now - t.t), t.velocity, t.radius,
                                   float(np.clip(0.5 * np.sqrt(np.trace(np.asarray(t.covariance)[2:, 2:])), 0.05, 0.4)))
                  for t in local.tracks if t.hits >= local.config.confirm_hits and np.linalg.norm(t.velocity) > local.config.moving_speed * 0.7]
        cfg = c.local
        cfg.w_reference = 0.6 * prior.weight
        r = _core.plan_local(grid, pose, np.asarray(velocity, float), field_, moving, prior.path, limit if limit > 0.05 else 0.0,
                             goal_distance, goal_yaw, cfg)
        cmd = np.array(r.command) if r.feasible else zero
        if 0 < np.hypot(cmd[0], cmd[1]) < c.creep_speed * 0.6 and abs(cmd[2]) < 0.12:
            cmd = zero.copy()  # below what the walking controller executes
        out = NavOutput(cmd, self.mode, limit, free, observation_age, self._path, r.trajectory if r.feasible else None, prior,
                        r.clearance if r.feasible else 0.0)
        self.stats.update(local_ms=r.ms, admissible=r.admissible)
        stuck = not r.feasible or (abs(cmd) < 1e-3).all()
        return self._supervise(now, out, stuck, r, grid, pose)

    def _no_plan(self, now: float, age: float, why: str) -> NavOutput:
        out = NavOutput(np.zeros(3), self.mode, observation_age=age, note=why)
        return self._supervise(now, out, True, None, None, None)

    def _supervise(self, now: float, out: NavOutput, stuck: bool, r, grid, pose) -> NavOutput:
        """Waits for moving obstacles, then turns to look around, then gives up with an explicit failure."""
        c = self.cfg
        base = Mode.EXPLORE if self.goal.position is None else Mode.GOTO
        if self._recovery is not None:
            start, turn = self._recovery
            if now - start < 1.6:
                self.mode = out.mode = Mode.RECOVERY
                out.command = np.array([0.0, 0.0, turn])
                out.note = "turning to update the map"
                return out
            self._recovery, self._blocked_since, self._last_plan = None, None, -1e9
        if not stuck:
            self._blocked_since = None
            if self.mode in (Mode.WAITING, Mode.RECOVERY):
                self.mode = base
            out.mode = self.mode
            return out
        if self._blocked_since is None:
            self._blocked_since = now
        if now - self._blocked_since > 0.4:
            self.mode = out.mode = Mode.WAITING
        if now - self._blocked_since > c.wait_time:
            self._recoveries += 1
            if self._recoveries > c.max_recoveries:
                if self.goal.position is None and self._frontier is not None:
                    self._visited.append(self._frontier)
                    self._frontier, self._recoveries, self._last_plan = None, 0, -1e9
                else:
                    self.mode = out.mode = Mode.FAILED
                    return out
            self._recovery = (now, c.recovery_turn if self._recoveries % 2 else -c.recovery_turn)
        return out

    @staticmethod
    def _local_sources(path: np.ndarray, p: np.ndarray, origin, shape, cell):
        """Sources of the local cost-to-go: the part of the global path ahead, each with its remaining length."""
        seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
        remaining = np.concatenate([np.cumsum(seg[::-1])[::-1], [0.0]])
        k = int(np.argmin(np.linalg.norm(path - p, axis=1)))
        lo, hi = origin + 3 * cell, origin + (np.array([shape[1], shape[0]]) - 3) * cell
        ahead = path[k:]
        inside = ((ahead > lo) & (ahead < hi)).all(1)
        if not inside.any():
            return None, None
        end = int(np.argmin(inside)) if not inside.all() else len(ahead)
        if end == 0:
            return None, None
        # Only the exit point is a source: intermediate points could sit on the far side of a new obstacle.
        j = k + end - 1
        return path[j:j + 1].astype(float), np.array([remaining[j]], np.float32)

    def _free_distance(self, state, esdf, origin, cell, pose, velocity) -> float:
        """Distance ahead that is known to be free, along the current direction of travel."""
        v = np.asarray(velocity[:2], float)
        a = pose[2] + (np.arctan2(v[1], v[0]) if np.linalg.norm(v) > 0.15 else 0.0)
        best = np.inf
        s = np.arange(0.1, 4.0, cell)
        for off in (-0.2, 0.0, 0.2):
            p = pose[:2] + np.outer(s, [np.cos(a), np.sin(a)]) + off * np.array([-np.sin(a), np.cos(a)])
            ij = np.floor((p - origin) / cell).astype(int)
            ok = (ij >= 0).all(1) & (ij[:, 0] < state.shape[1]) & (ij[:, 1] < state.shape[0])
            blocked = np.ones(len(p), bool)
            blocked[ok] = state[ij[ok, 1], ij[ok, 0]] != FREE
            # Unknown cells under the robot itself are not a hazard.
            blocked &= ~((s < 0.45) & (np.where(ok, state[np.clip(ij[:, 1], 0, state.shape[0] - 1), np.clip(ij[:, 0], 0, state.shape[1] - 1)], 0) != OBSTACLE))
            if blocked.any():
                best = min(best, float(s[int(np.argmax(blocked))]))
        return min(best, 4.0)


def remaining_path(path: np.ndarray, p: np.ndarray, max_offset: float = 0.8) -> np.ndarray | None:
    """Part of a polyline that still lies ahead, starting at p; None when p has left the polyline."""
    a, d = path[:-1], np.diff(path, axis=0)
    u = np.clip(((p - a) * d).sum(1) / np.maximum((d ** 2).sum(1), 1e-9), 0, 1)
    dist = np.linalg.norm(a + u[:, None] * d - p, axis=1)
    k = int(np.argmin(dist))
    return np.vstack([p, path[k + 1:]]) if dist[k] < max_offset else None


def path_cost(path: np.ndarray, state: np.ndarray, esdf: np.ndarray, origin, cell: float, cfg: NavigatorConfig) -> float:
    """Cost of a polyline under the same model as the global planner, inf when it is blocked."""
    c = cfg.grid
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-6:
        return 0.0
    q = np.arange(0.5 * cell, s[-1], cell)
    p = np.column_stack([np.interp(q, s, path[:, 0]), np.interp(q, s, path[:, 1])])
    ij = np.floor((p - origin) / cell).astype(int)
    if (ij < 0).any() or (ij[:, 0] >= state.shape[1]).any() or (ij[:, 1] >= state.shape[0]).any():
        return float("inf")
    st, d = state[ij[:, 1], ij[:, 0]], esdf[ij[:, 1], ij[:, 0]]
    near_start = q < c.escape_radius
    if ((st >= OBSTACLE) & ~near_start).any() or ((d < c.inscribed * 0.9) & ~near_start).any():
        return float("inf")
    k = 1 + c.clearance_weight * np.square(np.clip((c.comfortable - d) / (c.comfortable - c.inscribed), 0, 2))
    return float(np.sum(np.where(st == 0, k * c.unknown_cost, k)) * cell)


def standoff_poses(grid: _core.Grid, state: np.ndarray, esdf: np.ndarray, origin, cell: float, target: np.ndarray, start: np.ndarray,
                   distance: float = 0.9, clearance: float = 0.40, n: int = 24) -> list[tuple[np.ndarray, float, float]]:
    """Standing positions around an object: free, reachable, with a line of sight, facing the object.
    Returns (position, yaw, cost) sorted by cost."""
    field_ = _core.cost_to_go(grid, np.asarray(start, float).reshape(1, 2), np.zeros(1, np.float32))
    out = []
    for r in (distance, distance + 0.3, distance - 0.25, distance + 0.6):
        for a in np.arange(n) * 2 * np.pi / n:
            p = target[:2] + r * np.array([np.cos(a), np.sin(a)])
            x, y = np.floor((p - origin) / cell).astype(int)
            if not (0 <= x < state.shape[1] and 0 <= y < state.shape[0]) or state[y, x] != FREE or esdf[y, x] < clearance or not np.isfinite(field_[y, x]):
                continue
            # The object itself is an obstacle, so the sight line is only checked up to its surface.
            s = np.linspace(0, 1, max(4, int(r / cell)))[:, None]
            q = np.floor((p + (target[:2] - p) * s * max(0.0, 1 - 0.35 / r) - origin) / cell).astype(int)
            q = q[(q[:, 0] >= 0) & (q[:, 1] >= 0) & (q[:, 0] < state.shape[1]) & (q[:, 1] < state.shape[0])]
            if (state[q[:, 1], q[:, 0]] == OBSTACLE).any():
                continue
            out.append((p, float(np.arctan2(target[1] - p[1], target[0] - p[0])), float(field_[y, x]) + 1.5 * abs(r - distance)))
        if out:
            break
    return sorted(out, key=lambda o: o[2])
