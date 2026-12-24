"""From a semantic answer (3D points in the map) to a place where the robot can stand and look at the object.

The answer of a language model is only a proposal. It is accepted when the map around it is known and a
free, reachable place with a line of sight exists; otherwise the caller learns why not and what to do.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Callable

import numpy as np

from realtime import _core
from realtime.mapping.global_grid import FREE, OBSTACLE, UNKNOWN


class ResolveStatus(str, Enum):
    OK = "ok"
    NO_TARGET = "no_target"          # the model found nothing: keep exploring
    UNKNOWN_AREA = "unknown_area"    # target lies in unmapped space: `position` is a place to look from
    OCCLUDED = "occluded"            # reachable places exist, but all are behind an obstacle, e.g. the other side of a wall
    UNREACHABLE = "unreachable"      # standing room exists, but no path leads there
    NO_ROOM = "no_room"              # nothing around the target is free with enough clearance


@dataclass
class Target:
    """One object hypothesis in the map frame. `points` may be a single point or a cloud on the object."""

    points: np.ndarray
    sigma: float = 0.0               # standard deviation of the position [m]
    score: float = 1.0
    label: str = ""
    distance: float | None = None    # best gap to keep, instead of `ResolveConfig.distance` [m]
    side: np.ndarray | None = None   # (2,) mean direction to the cameras that have seen it, see `ObjectMap`
    tried: list = field(default_factory=list)            # standing places that were no help; another one is better

    @property
    def center(self) -> np.ndarray:
        return np.median(np.atleast_2d(self.points), axis=0)

    @property
    def radius(self) -> float:
        """Horizontal half size, insensitive to a few stray points."""
        d = np.linalg.norm(np.atleast_2d(self.points)[:, :2] - self.center[:2], axis=1)
        return float(np.percentile(d, 80))


@dataclass
class ResolveConfig:
    distance: float = 0.9            # gap between the robot centre and the object surface [m]
    clearance: float = 0.40          # [m]
    max_radius: float = 1.0          # larger clouds are treated as this size [m]
    known_radius: float = 0.6        # neighbourhood that has to be mapped [m]
    known_share: float = 0.35
    score_weight: float = 3.0        # travel one unit of score is worth [m]
    look_radius: float = 4.0         # where to look for a place next to an unknown target [m]
    eye_height: float = 1.2          # camera above the ground, for the optional 3D sight line [m]
    ground: float = 0.0              # ground height in the map frame [m]


@dataclass
class Resolution:
    goal_id: int
    status: ResolveStatus
    position: np.ndarray | None = None
    yaw: float | None = None
    target: np.ndarray | None = None
    target_index: int = -1
    cost: float = np.inf
    note: str = ""

    @property
    def ok(self) -> bool:
        return self.status is ResolveStatus.OK


def resolve(goal_id: int, targets: list[Target], start: np.ndarray, state: np.ndarray, esdf: np.ndarray, origin: np.ndarray, cell: float,
            cfg: ResolveConfig | None = None, sight: Callable[[np.ndarray, np.ndarray], bool] | None = None) -> Resolution:
    """Chooses the best target that can be approached. `state`, `esdf`, `origin` come from GlobalGrid.snapshot.

    `sight(eye, target)` is an optional 3D visibility test. Without it an object in the middle of a table is
    reported as occluded, because the 2D grid cannot tell a table from a wall."""
    c = cfg or ResolveConfig()
    start, origin = np.asarray(start, float)[:2], np.asarray(origin, float)
    if not targets:
        return Resolution(goal_id, ResolveStatus.NO_TARGET, note="no hypothesis")
    grid, ways = _core.Grid(state, esdf, cell, origin), _core.GridPlannerConfig()
    for ways.allow_unknown in (False, True):             # the unknown is much larger than a building, and seldom needed
        travel = _core.cost_to_go(grid, start.reshape(1, 2), np.zeros(1, np.float32), ways)
        good, bad = [], []
        for k, t in enumerate(targets):
            r = _single(goal_id, t, state, esdf, origin, cell, travel, c, sight)
            r.target_index, r.target = k, t.center
            (good if r.ok else bad).append((r.cost - c.score_weight * t.score, k, r))
        if good:
            return min(good, key=lambda g: g[:2])[2]
        # Report the failure that is most worth acting on.
        rank = [ResolveStatus.UNKNOWN_AREA, ResolveStatus.OCCLUDED, ResolveStatus.UNREACHABLE, ResolveStatus.NO_ROOM]
        worst = min(bad, key=lambda b: (rank.index(b[2].status), b[0] if np.isfinite(b[0]) else 1e9, b[1]))[2]
        if worst.position is not None:
            break
    return worst


def _single(goal_id, t: Target, state, esdf, origin, cell, travel, c: ResolveConfig, sight) -> Resolution:
    p, r = t.center, min(t.radius, c.max_radius)
    near = _disc(p[:2], max(c.known_radius, 2 * t.sigma), state, origin, cell)
    known = float((state[near[1], near[0]] != UNKNOWN).mean()) if near is not None else 0.0
    if known < c.known_share:
        q = _nearest(p[:2], c.look_radius, state, esdf, origin, cell, travel, c.clearance)
        note = f"{known:.0%} of the surroundings are mapped"
        if q is None:
            return Resolution(goal_id, ResolveStatus.UNKNOWN_AREA, note=note + ", no reachable place near it")
        return Resolution(goal_id, ResolveStatus.UNKNOWN_AREA, q[0], float(np.arctan2(p[1] - q[0][1], p[0] - q[0][0])), cost=q[1], note=note)

    d = (c.distance if t.distance is None else t.distance) + r + min(t.sigma, 0.5)
    front, places, best = _front(p[:2], t.side, state, origin, cell), [], None
    room = reachable = False
    # The best distance first. Any other is better than none: a small room, a table in the way.
    for ring in (d, d + 0.3, d - 0.25, d + 0.6, *np.arange(d - 0.75, c.distance + r, -0.5)):
        fresh = False
        for a in np.arange(24) * 2 * np.pi / 24:
            q = p[:2] + ring * np.array([np.cos(a), np.sin(a)])
            x, y = np.floor((q - origin) / cell).astype(int)
            if not (0 <= x < state.shape[1] and 0 <= y < state.shape[0]) or state[y, x] != FREE or esdf[y, x] < c.clearance:
                continue
            room = True
            if not np.isfinite(travel[y, x]):
                continue
            reachable = True
            again = any(np.linalg.norm(q - u) < 0.8 for u in t.tried)
            cost = float(travel[y, x]) + 1.5 * abs(ring - d) + 5.0 * again
            places.append((cost, q))
            # The object itself is an obstacle, so the line to it is only checked up to its surface.
            flat = _clear(q, p[:2] + (q - p[:2]) * min(1.0, 0.35 / ring), state, origin, cell) and (front is None or _clear(q, front, state, origin, cell))
            if flat:
                fresh = fresh or not again
                if best is None or cost < best[0]:
                    best = cost, q, ""
        if fresh:
            break
    if best is None and sight is not None and len(p) > 2:
        for cost, q in sorted(places, key=lambda s: s[0]):
            eye = np.array([*q, c.ground + c.eye_height])
            if sight(eye, p) and (front is None or sight(eye, np.array([*front, p[2]]))):
                best = cost, q, "3D sight line"
                break
    if best is not None:
        cost, q, note = best
        return Resolution(goal_id, ResolveStatus.OK, q, float(np.arctan2(p[1] - q[1], p[0] - q[0])), cost=cost, note=note)
    return Resolution(goal_id, ResolveStatus.OCCLUDED if reachable else ResolveStatus.UNREACHABLE if room else ResolveStatus.NO_ROOM)


def _clear(a, b, state, origin, cell) -> bool:
    """Whether no obstacle lies on the line between two places."""
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / (0.5 * cell))))
    x, y = np.floor((a + (b - a) * np.linspace(0, 1, n)[:, None] - origin) / cell).astype(int).T
    ok = (x >= 0) & (y >= 0) & (x < state.shape[1]) & (y < state.shape[0])
    return not (state[y[ok], x[ok]] == OBSTACLE).any()


def _front(p, side, state, origin, cell) -> np.ndarray | None:
    """A free place up to half a metre before the thing, on the side from which it has been seen. A line that leads there does
    not pass through the wall behind the thing. None when it has been seen from everywhere, or nobody knows."""
    n = 0.0 if side is None else float(np.linalg.norm(side))
    if n < 0.5:
        return None
    first = last = None
    for s in np.arange(0.0, 2.5, 0.5 * cell):
        q = p + s / n * np.asarray(side, float)
        x, y = np.floor((q - origin) / cell).astype(int)
        if 0 <= x < state.shape[1] and 0 <= y < state.shape[0] and state[y, x] == FREE:
            first, last = s if first is None else first, q
        elif first is not None:
            break
        if first is not None and s >= first + 0.5:
            break
    return last


def _disc(p, radius, state, origin, cell):
    r = int(np.ceil(radius / cell))
    y, x = np.mgrid[-r:r + 1, -r:r + 1]
    m = x * x + y * y <= r * r
    i = np.floor((p - origin) / cell).astype(int)
    x, y = x[m] + i[0], y[m] + i[1]
    ok = (x >= 0) & (y >= 0) & (x < state.shape[1]) & (y < state.shape[0])
    return (x[ok], y[ok]) if ok.any() else None


def _nearest(p, radius, state, esdf, origin, cell, travel, clearance):
    """Reachable free place closest to p."""
    d = _disc(p, radius, state, origin, cell)
    if d is None:
        return None
    x, y = d
    m = (state[y, x] == FREE) & (esdf[y, x] >= clearance) & np.isfinite(travel[y, x])
    if not m.any():
        return None
    q = (np.column_stack([x[m], y[m]]) + 0.5) * cell + origin
    k = int(np.argmin(np.linalg.norm(q - p, axis=1)))
    return q[k], float(travel[y[m][k], x[m][k]])


class PointSight:
    """3D line of sight through a map cloud, for the `sight` argument of `resolve`."""

    def __init__(self, map_points: np.ndarray, radius: float = 0.07, stop_short: float = 0.35):
        from scipy.spatial import cKDTree

        self.tree, self.radius, self.stop_short = cKDTree(map_points), radius, stop_short

    def __call__(self, eye: np.ndarray, target: np.ndarray) -> bool:
        d = target - eye
        n = float(np.linalg.norm(d))
        s = np.arange(0.2, n - self.stop_short, self.radius)
        if not len(s):
            return True
        return bool(np.isinf(self.tree.query(eye + d / n * s[:, None], distance_upper_bound=self.radius)[0]).all())
