"""Goal handling, global planning, exploration and the velocity command.

Two halves that may live in different processes. `GlobalPlanner` works in the map frame, takes tens of milliseconds
and answers with a route. `LocalNavigator` steers in the odometry frame at 10-20 Hz with the newest local map and
keeps doing so when the other half is slow or gone. They are joined by T_map_odom, which travels together with the
route: a loop closure bends the route but never makes the local planner jump.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from realtime import _core
from realtime.geometry import inv, transform, wrap, yaw_of
from realtime.mapping.global_grid import FREE, OBSTACLE, UNKNOWN, GlobalGrid, fill_pinholes
from realtime.runtime.messages import Goal, Guidance, LocalView, Report

from .reanchor import ReanchorConfig, Reanchored, StampedPath, reanchor


class Mode(str, Enum):
    IDLE = "idle"
    GOTO = "goto"
    EXPLORE = "explore"
    ARRIVED = "arrived"
    WAITING = "waiting"      # path blocked, probably by something that moves
    RECOVERY = "recovery"
    FAILED = "failed"


FOLLOW_MODEL = 0.6                     # decides between ways that the planner finds equally good, hardly more


@dataclass
class NavigatorConfig:
    max_speed: float = 0.5
    max_yaw_rate: float = 0.6
    goal_radius: float = 0.30          # [m]
    goal_yaw_tolerance: float = 0.20   # [rad]
    final_speed: float = 0.22          # for the last steps to the goal [m/s]
    replan_period: float = 0.5         # global plan [s]
    path_switch: float = 0.12          # relative gain needed to leave the current route
    route_width: float = 0.5           # so far beside the route the local way may lead through what the local map does not know [m]
    wait_time: float = 2.0             # standing still for this long starts a recovery [s]
    progress_time: float = 6.0         # so does moving without getting closer to the goal [s]
    progress_step: float = 0.15        # what counts as closer [m]
    people_time: float = 20.0          # so much longer if people move about nearby: they may be in the way, and will go away [s]
    people_radius: tuple = (2.5, 1.2)  # what is nearby on the way, and for a turn on the spot [m]
    recovery_time: float = 2.4         # one recovery: away from what is close, or a turn to look around [s]
    recovery_turn: float = 1.2         # [rad]
    max_recoveries: int = 6
    frontier_min_cells: int = 8
    frontier_gain: float = 0.35        # value of one metre of frontier in metres of travel
    frontier_semantic: float = 6.0     # travel a full semantic score is worth [m]
    frontier_switch: float = 2.0       # improvement needed to abandon the current frontier [m]
    search_patience: float = 6.0       # no frontier for this long, looking around included, ends a search [s]
    blind_person_speed: float = 1.2    # of somebody who steps out from behind something; 0 switches the rule off [m/s]
    blind_reaction: float = 0.5        # from the first view of a person to the first slower step [s]
    blind_min_speed: float = 0.25      # past blind corners the robot is not made slower than this [m/s]
    guidance_timeout: float = 5.0      # without news from the global planner the robot stands still after this [s]
    follow_model: float = 0.0          # how much a learned planner counts in the choice of a command, see FOLLOW_MODEL; 0: it is only compared
    grid: _core.GridPlannerConfig = field(default_factory=_core.GridPlannerConfig)
    local: _core.LocalPlannerConfig = field(default_factory=_core.LocalPlannerConfig)
    reanchor: ReanchorConfig = field(default_factory=ReanchorConfig)


@dataclass
class NavOutput:
    command: np.ndarray                # vx vy wz
    mode: Mode
    speed_limit: float = 0.0
    time_to_collision: float = 0.0             # of the chosen command with the static world, at most the horizon
    observation_age: float = 0.0
    global_path: np.ndarray | None = None      # map frame
    local_path: np.ndarray | None = None       # odometry frame, x y yaw
    prior: Reanchored | None = None
    clearance: float = 0.0
    note: str = ""


class GlobalPlanner:
    """Route to the goal, or to the next frontier while the goal is still unknown."""

    def __init__(self, config: NavigatorConfig):
        self.cfg = config
        self.goal: Goal | None = None
        self.path: np.ndarray | None = None      # (n, 2) map frame
        self.exhausted = False
        self.frontiers: list = []
        self.semantic_score = None      # optional callable: map positions (N, 2) -> scores in [0, 1]
        self.stats: dict[str, float] = {}
        self._count = 0
        self._last = -np.inf
        self._seen = (0, 0)             # requests of the local half that have been answered
        self._frontier: np.ndarray | None = None
        self._visited: list[np.ndarray] = []
        self._empty_since: float | None = None

    def go_to(self, position, yaw: float | None = None, label: str = "", again: bool = False) -> Goal:
        """`again`: part of a longer task that remembers which frontiers have been tried."""
        return self._set(Goal(self._next(), np.asarray(position, float)[:2], yaw, label), again)

    def explore(self, label: str = "", again: bool = False) -> Goal:
        return self._set(Goal(self._next(), None, None, label), again)

    def resolve(self, goal_id: int, position, yaw: float | None = None) -> bool:
        """Turns a running search into a metric goal. Late answers for an older goal are ignored."""
        if self.goal is None or self.goal.id != goal_id:
            return False
        self._set(Goal(goal_id, np.asarray(position, float)[:2], yaw, self.goal.label))
        return True

    def cancel(self) -> None:
        self._set(None)

    def take_over(self, g: Goal | None) -> None:
        """Continues the task of a planner that has died. The local half already knows the goal under this number."""
        self._set(g)
        self._count = g.id if g is not None else 0

    def follow(self, shift) -> None:
        """The map has been corrected. `shift` takes a map position and returns the correction (4 x 4) of the map around it, so
        that goals and frontiers stay where they are relative to the walls."""
        def move(p):
            return transform(shift(p), np.array([[p[0], p[1], 0.0]]))[0, :2]

        g = self.goal
        if g is not None and g.position is not None:
            self.goal = Goal(g.id, move(g.position), None if g.yaw is None else float(wrap(g.yaw + yaw_of(shift(g.position)))), g.label)
        self._frontier = None if self._frontier is None else move(self._frontier)
        self._visited = [move(v) for v in self._visited]
        self._last = -np.inf                     # plan again at the next opportunity

    def count_on(self, known: int) -> None:
        """The local half knows a goal under this number, perhaps from a planner before this one. The next goal gets another."""
        self._count = max(self._count, known)

    def _next(self) -> int:
        self._count += 1
        return self._count

    def _set(self, g: Goal | None, again: bool = False) -> Goal | None:
        self.goal, self.path, self.exhausted, self._last, self._seen = g, None, False, -np.inf, None
        self._frontier, self._visited, self._empty_since, self.frontiers = None, self._visited if again else [], None, []
        return g

    def update(self, now: float, grid: GlobalGrid, local: LocalView, T_odom_imu: np.ndarray, T_map_odom: np.ndarray, start: np.ndarray,
               report: Report) -> bool:
        """Plans when it is time to. `start` is the robot position in the map, `report` comes from the local half."""
        if self.goal is None:
            return False
        if report.goal_id == self.goal.id:
            if report.mode in (Mode.ARRIVED, Mode.FAILED):
                return False
            before, self._seen = self._seen, (report.replan, report.give_up)
            if before is not None and self._seen != before:
                if report.give_up != before[1] and self._frontier is not None:
                    self._visited.append(self._frontier)
                    self._frontier = None
                self._last = -np.inf
        if now - self._last < self.cfg.replan_period:
            return False
        self._last = now
        c = self.cfg
        live = grid.make_patch(-1, local, T_odom_imu, compress=False)
        state, esdf, origin = grid.snapshot(live, T_map_odom, [] if self.goal.position is None else [self.goal.position])
        g = _core.Grid(state, esdf, grid.cell, origin)
        start = np.asarray(start, float)
        if self.goal.position is None:
            target = self._choose_frontier(g, start, grid)
            if target is None:
                self._empty_since = now if self._empty_since is None else self._empty_since
                self.path, self.exhausted = None, now - self._empty_since >= c.search_patience
                return True
            self._empty_since = None
        else:
            target = self.goal.position
        r = _core.plan_path(g, start, target, c.grid, 1.0)
        self.stats.update(plan_ms=r.ms, expanded=r.expanded, cells=state.size)
        new = np.asarray(r.path) if r.ok else None
        if new is not None and self.path is not None and np.linalg.norm(self.path[-1] - new[-1]) < 0.5:
            # Two routes of nearly equal cost must not alternate: keep the old one unless the new one is clearly better.
            old = remaining_path(self.path, start)
            if old is not None and path_cost(old, state, esdf, origin, grid.cell, c) * (1 - c.path_switch) <= path_cost(new, state, esdf, origin, grid.cell, c):
                new = old
        self.path = new
        if not r.ok and self.goal.position is None:
            self._visited.append(target)  # this frontier cannot be reached after all
            self._frontier = None
        return True

    def open_frontiers(self, g: _core.Grid, start: np.ndarray) -> list:
        """Borders of the unknown that have not been tried yet."""
        self.frontiers = _core.find_frontiers(g, start, self.cfg.grid, self.cfg.frontier_min_cells)
        return [f for f in self.frontiers if all(np.linalg.norm(f.point - v) > 0.8 for v in self._visited)]

    def _choose_frontier(self, g, start, grid) -> np.ndarray | None:
        c = self.cfg
        fs = self.open_frontiers(g, start)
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


class DriftObserver:
    """Slow difference between what the walking controller is told and what it does, for example the sideways creep of a
    robot that steps on the spot. The planner assumes that commands are followed; taking the drift off makes it true."""

    def __init__(self, tau: float = 3.0, lag: float = 0.35, limit=(0.08, 0.08, 0.10)):
        self.tau, self.lag, self.limit = tau, lag, np.asarray(limit)
        self.bias, self._expected, self._t = np.zeros(3), np.zeros(3), None

    def update(self, now: float, released: np.ndarray, measured: np.ndarray) -> None:
        dt, self._t = 0.0 if self._t is None else float(np.clip(now - self._t, 0.0, 0.3)), now
        self._expected += (released - self._expected) * (1 - np.exp(-dt / self.lag))
        if np.any(released):                     # a standing robot does not drift
            self.bias = np.clip(self.bias + (measured - self._expected - self.bias) * dt / self.tau, -self.limit, self.limit)

    def correct(self, command: np.ndarray) -> np.ndarray:
        return command - self.bias if np.any(command) else command


class Gaits:
    """How people walked before they slowed down. Somebody who does that may be turning round, and how far the turn has got follows
    from the speed that is gone. Somebody who is slow for longer than a turn takes is simply slow."""

    def __init__(self, memory: float = 1.5):
        self.memory, self._known = memory, {}

    def update(self, tracks: list) -> list[np.ndarray]:
        known, self._known = self._known, {}
        for k in tracks:
            v = np.array(k.velocity, float)
            since, gait = known.get(k.id, (k.t, v))
            if np.linalg.norm(v) >= 0.8 * np.linalg.norm(gait) or k.t - since > self.memory:
                since, gait = k.t, v
            self._known[k.id] = since, gait
        return [self._known[k.id][1] for k in tracks]


def _variant(config: _core.LocalPlannerConfig, **changes) -> _core.LocalPlannerConfig:
    out = _core.LocalPlannerConfig()
    for k in dir(config):
        if not k.startswith("_"):
            setattr(out, k, changes.get(k, getattr(config, k)))
    return out


class LocalNavigator:
    """Follows the route around everything the local map shows, and decides when to wait, look around or give up."""

    def __init__(self, config: NavigatorConfig):
        self.cfg = c = config
        c.local.max_vx, c.local.max_wz = c.max_speed, c.max_yaw_rate
        import os
        for kv in filter(None, os.environ.get("G1RT_LOCAL", "").split(",")):
            k, v = kv.split(":"); assert hasattr(c.local, k), k; setattr(c.local, k, type(getattr(c.local, k))(float(v)))
        self._away = _variant(c.local, w_clearance=4.0, w_lateral=0.2, w_backward=0.2, comfortable=0.6)
        # With the usual weights the wish for more room balances the last third of a radian of a turn, and the robot stands still.
        self._turn = _variant(c.local, w_clearance=0.2, w_heading=3.0)
        self.drift, self.gaits = DriftObserver(lag=c.local.lag_v), Gaits()
        self.guidance: Guidance | None = None
        self.goal: Goal | None = None
        self.mode = Mode.IDLE
        self.replan = self.give_up = 0       # requests to the global half, see Report
        self.stats: dict[str, float] = {}
        self._stepped = 0.0                  # time of the last step
        self._decided: tuple | None = None   # time of the last choice, the command, and since when it has been about the same
        self._restart()

    def _restart(self) -> None:
        self._blocked_since: float | None = None
        self._best = self._best_turn = np.inf       # shortest remaining way and last turn so far,
        self._best_t: float | None = None           # when one of them got shorter, or since when the robot has tried,
        self._excused = 0.0                         # and for how long people have been nearby since then
        self._recovery: tuple[float, float | None] | None = None      # start, target yaw or None for stepping away
        self._recoveries = 0

    def accept(self, g: Guidance) -> None:
        """Newest answer of the global planner. A changed goal starts a new task."""
        old, new, self.guidance = self.goal, g.goal, g
        # The same goal may have moved a little together with the map.
        same = old is new or (old is not None and new is not None and old.id == new.id and (old.position is None) == (new.position is None))
        if not same:
            self.mode = Mode.IDLE if new is None else Mode.EXPLORE if new.position is None else Mode.GOTO
            self._restart()
        self.goal = new
        if g.exhausted and self.mode is not Mode.ARRIVED:
            self.mode = Mode.FAILED

    def step(self, now: float, local: LocalView, T_odom_body: np.ndarray, velocity: np.ndarray, observation_age: float,
             prediction: StampedPath | None = None, released: np.ndarray | None = None, free: bool = True) -> NavOutput:
        """One control period. `T_odom_body` is the pose predicted for the moment the command takes effect,
        `observation_age` the age of the newest obstacle information at that moment, `released` the command that the
        safety gate really passed on. `free`: False while no command can move the robot, whatever it says."""
        c = self.cfg
        velocity = np.asarray(velocity, float)
        if released is not None:                 # what nobody carries out says nothing about how the robot follows
            self.drift.update(now, np.asarray(released, float) if free else np.zeros(3), velocity)
        out = NavOutput(np.zeros(3), self.mode, observation_age=observation_age)
        if self.goal is None or self.mode in (Mode.IDLE, Mode.ARRIVED, Mode.FAILED):
            return out
        silent, passed, self._stepped = now - self.guidance.t > c.guidance_timeout, now - self._stepped, now
        if self._best_t is None:
            self._best_t, passed = now, 0.0
        elif silent or not free:             # it stands, but not because something is in its way: all clocks stop meanwhile
            self._best_t += passed
            if self._blocked_since is not None:
                self._blocked_since += passed
            if self._recovery is not None:
                self._recovery = self._recovery[0] + passed, self._recovery[1]
            passed = 0.0
        if silent:
            out.mode, out.note = Mode.WAITING, "mapping process is silent"
            return out
        out.global_path = route = self.guidance.path
        T_odom_map = inv(self.guidance.T_map_odom)
        yaw = yaw_of(T_odom_body)
        pose = np.array([*T_odom_body[:2, 3], yaw])
        state, esdf = fill_pinholes(local.state), local.esdf
        cell, origin = local.config.cell, local.grid_origin
        grid = _core.Grid(state, esdf, cell, origin)
        x, y = np.floor((pose[:2] - origin) / cell).astype(int)
        near = float(esdf[y, x]) if 0 <= y < state.shape[0] and 0 <= x < state.shape[1] else np.inf      # distance of the body centre to the next obstacle
        tracks = [t for t in local.tracks if t.walks or (t.hits >= 2 and np.linalg.norm(t.velocity) > local.config.moving_speed * 0.7)]
        moving = [_core.MovingDisc(t.position + t.velocity * max(0.0, now - t.t), t.velocity, t.radius,
                                   float(np.clip(np.sqrt(0.5 * np.trace(np.asarray(t.covariance)[2:, 2:])), 0.05, 0.8)), gait)
                  for t, gait in zip(tracks, self.gaits.update(tracks))]

        told = None if released is None else np.asarray(released, float) if free else np.zeros(3)
        decided, decided_for = None, 0.0         # nothing to stick to, unless the last step was a moment ago and had an effect
        if self._decided is not None and free and now - self._decided[0] < 0.35:
            decided, decided_for = self._decided[1], now - self._decided[2]

        def plan(config, field_=None, reference=None, limit=c.max_speed, distance=1e9, heading=np.nan) -> bool:
            """Fills `out`. Returns whether the robot moves."""
            config.creep = self.drift.bias
            r = _core.plan_local(grid, pose, velocity, field_, moving, reference, limit, distance, heading, config, observation_age, told, decided, decided_for)
            self.stats.update(local_ms=r.ms, admissible=r.admissible)
            out.speed_limit, out.clearance, out.time_to_collision = limit, r.clearance, r.time_to_collision
            cmd = np.array(r.command) if r.feasible else np.zeros(3)
            if not cmd[:2].any() and abs(cmd[2]) < 0.05:
                cmd[:] = 0.0
            since = now if decided is None or np.linalg.norm((cmd - decided) * [1.0, 1.0, 0.3]) > 0.15 else now - decided_for
            self._decided = now, cmd, since
            out.command, out.local_path = self.drift.correct(cmd), r.trajectory if r.feasible else None
            return bool(cmd.any())

        if self._recovery is not None:
            since, target = self._recovery
            if now - since < c.recovery_time:
                self.mode = out.mode = Mode.RECOVERY
                if target is None:
                    out.note = "stepping away from what is close"
                    plan(self._away)
                else:
                    out.note = "turning to update the map"
                    plan(c.local, limit=0.0, distance=0.0, heading=target)
                return out
            self._recovery, self._blocked_since, self._best, self._best_turn, self._best_t, self._excused = None, None, np.inf, np.inf, now, 0.0
            self.replan += 1

        nearest = min((float(np.linalg.norm(t.position - pose[:2])) for t in tracks), default=np.inf)
        goal_distance, goal_yaw = np.inf, np.nan
        if self.goal.position is not None:
            gp = transform(T_odom_map, np.array([[*self.goal.position, 0.0]]))[0, :2]
            goal_distance = float(np.linalg.norm(gp - pose[:2]))
            if self.goal.yaw is not None:
                goal_yaw = float(wrap(self.goal.yaw + yaw_of(T_odom_map)))
            if goal_distance < c.goal_radius:
                if self.goal.yaw is None or abs(wrap(goal_yaw - yaw)) < c.goal_yaw_tolerance:
                    self.mode = out.mode = Mode.ARRIVED
                    return out
                out.note = "final turn"
                moves, turn = plan(self._turn, limit=0.0, distance=0.0, heading=goal_yaw), abs(float(wrap(goal_yaw - yaw)))
                if turn < self._best_turn - c.goal_yaw_tolerance:
                    self._best_turn, self._best_t, self._excused = turn, now, 0.0
                elif nearest < c.people_radius[1]:
                    self._excused += passed
                return self._supervise(now, out, self._gets_on(now, out) and moves, pose[2], near)

        if route is None or len(route) < 2:
            out.note = "no global path"
            return self._supervise(now, out, False, pose[2], near)
        path = transform(T_odom_map, np.column_stack([route, np.zeros(len(route))]))[:, :2]
        sources, cost = self._local_sources(path, pose[:2], origin, state.shape, cell)
        if sources is None:
            out.note = "path leaves the local map behind"
            return self._supervise(now, out, False, pose[2], near)
        field_ = _core.cost_to_go(_core.Grid(self._only_along(path, state, origin, cell), esdf, cell, origin), sources, cost, c.grid)

        def clearance_at(p):
            ij = np.floor((p - origin) / cell).astype(int)
            ok = (ij >= 0).all(1) & (ij[:, 0] < state.shape[1]) & (ij[:, 1] < state.shape[0])
            d = np.zeros(len(p))
            d[ok] = esdf[ij[ok, 1], ij[ok, 0]]
            return d

        out.prior = reanchor(prediction, now, pose[:2], self.goal.id, clearance_at, c.reanchor)
        c.local.w_reference = c.follow_model * out.prior.weight
        limit = c.max_speed if goal_distance > 1.0 else min(c.max_speed, max(c.final_speed, 0.6 * goal_distance))
        limit = min(limit, self._blind_limit(local.blind, pose))
        moves = plan(c.local, field_, out.prior.path, limit)         # the heading of the goal has to wait until the robot is there

        # Distance to go at the robot; the smallest value nearby, because the robot itself may stand in an inflated cell.
        r = int(0.3 / cell)
        to_go = float(field_[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1].min(initial=np.inf))
        if to_go < self._best - c.progress_step or to_go > self._best + 0.6:
            self._best, self._best_t, self._excused = to_go, now, 0.0        # closer, or a new and longer route
        elif nearest < c.people_radius[0]:
            self._excused += passed
        return self._supervise(now, out, self._gets_on(now, out) and moves, pose[2], near)

    def _blind_limit(self, blind: np.ndarray, pose: np.ndarray) -> float:
        """Speed from which the robot still comes to rest before somebody who steps out of a hidden place reaches it. People
        cannot be asked to do the same, but nobody may be walked into by a robot that could not see them."""
        c = self.cfg
        if not len(blind) or c.blind_person_speed <= 0:
            return np.inf
        d = blind - pose[:2]
        cs, sn = np.cos(pose[2]), np.sin(pose[2])
        ahead, side = cs * d[:, 0] + sn * d[:, 1], -sn * d[:, 0] + cs * d[:, 1]
        front = ahead > 0.0
        if not front.any():
            return np.inf
        room = max(0.0, float(np.hypot(ahead[front] - 0.05, side[front]).min()) - 0.65)      # hull of the robot 0.40 m, person 0.25 m
        # room = person * (reaction + v / decel) + v * reaction + v^2 / (2 decel), solved for v
        a, t = c.local.decel, c.blind_reaction
        b = c.blind_person_speed / a + t
        v = a * (np.sqrt(max(0.0, b * b + 2.0 * (room - c.blind_person_speed * t) / a)) - b)
        return max(c.blind_min_speed, float(v))

    def _gets_on(self, now: float, out: NavOutput) -> bool:
        """A robot that has not come closer for long is treated like one that has been standing still for long."""
        if now - self._best_t <= self.cfg.progress_time + min(self._excused, self.cfg.people_time):
            return True
        out.note, self._blocked_since = "no progress", -np.inf
        return False

    def _supervise(self, now: float, out: NavOutput, moves: bool, yaw: float, near: float) -> NavOutput:
        """Waits for what may go away, then steps away or looks around, then gives up with an explicit failure."""
        c = self.cfg
        if moves:
            self._blocked_since = None
            if self.mode in (Mode.WAITING, Mode.RECOVERY):
                self.mode = Mode.EXPLORE if self.goal.position is None else Mode.GOTO
            out.mode = self.mode
            return out
        if self._blocked_since is None:
            self._blocked_since = now
        if now - self._blocked_since > 0.4:
            self.mode = out.mode = Mode.WAITING
        if now - self._blocked_since > c.wait_time:
            self._recoveries += 1
            if self._recoveries > c.max_recoveries:
                if self.goal.position is not None:
                    self.mode = out.mode = Mode.FAILED
                    out.command = np.zeros(3)
                    return out
                self.give_up += 1                    # another frontier may still be reachable
                self._recoveries = 0
            step_away = near < 0.55 and self._recoveries % 2 == 1
            self._recovery = now, None if step_away else yaw + c.recovery_turn * (1 if self._recoveries % 4 < 2 else -1)
        return out

    def _only_along(self, path: np.ndarray, state: np.ndarray, origin, cell: float) -> np.ndarray:
        """Closes the ground that is unknown here, except along the route. The route knows the walls that the robot has seen
        earlier or in another task; a short cut would lead through them, and back again as soon as they come into view."""
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
        u = np.arange(0.0, s[-1] + cell, cell)
        ij = np.floor((np.column_stack([np.interp(u, s, path[:, 0]), np.interp(u, s, path[:, 1])]) - origin) / cell).astype(int)
        ij = ij[(ij >= 0).all(1) & (ij[:, 0] < state.shape[1]) & (ij[:, 1] < state.shape[0])]
        on = np.zeros(state.shape, np.uint8)
        on[ij[:, 1], ij[:, 0]] = 1
        return np.where((state == UNKNOWN) & (_core.distance_transform(on) * cell > self.cfg.route_width), OBSTACLE, state).astype(np.uint8)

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


class Navigator:
    """Both halves in one process. Goals given here are known to both of them at once."""

    def __init__(self, local: LocalNavigator, planner: GlobalPlanner, publish):
        self.local, self.planner, self._publish = local, planner, publish

    goal = property(lambda self: self.planner.goal)
    mode = property(lambda self: self.local.mode)
    path = _path = property(lambda self: self.planner.path)
    frontiers = property(lambda self: self.planner.frontiers)
    stats = property(lambda self: self.planner.stats | self.local.stats)
    semantic_score = property(lambda self: self.planner.semantic_score, lambda self, f: setattr(self.planner, "semantic_score", f))

    def go_to(self, position, yaw: float | None = None, label: str = "") -> Goal:
        return self._then(self.planner.go_to(position, yaw, label))

    def explore(self, label: str = "") -> Goal:
        return self._then(self.planner.explore(label))

    def resolve(self, goal_id: int, position, yaw: float | None = None) -> bool:
        return self._then(self.planner.resolve(goal_id, position, yaw))

    def cancel(self) -> None:
        self._then(self.planner.cancel())

    def _then(self, result):
        self._publish()
        return result


def remaining_path(path: np.ndarray, p: np.ndarray, max_offset: float = 0.8) -> np.ndarray | None:
    """Part of a polyline that still lies ahead, starting at p; None when p has left the polyline."""
    if len(path) == 1:                           # the goal is where the robot stood when the route was planned
        path = np.vstack([path, path])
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
