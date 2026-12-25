"""Places that an operator has closed, for what no sensor on the robot shows: a glass wall, a thin rope, a room it must not enter.

Two points are a line that is not to be crossed, three or more the corners of an area. They belong to the map: a loop closure takes
them along, they are stored with it, and they hold as soon as the robot is recognised in it. On a grid their ground is marked as
DROP. Nobody walks there, but unlike an obstacle it is no surface that needs a picture, and it hides nothing: what stands behind a
glass wall can be seen and pointed at from in front of it.

    NoGo     all areas of one map
    close    for the route, on the global grid
    Fence    for the control half: on the local map, and as returns that stop the robot when nothing else does
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from realtime.geometry import transform, yaw_of

from .cells import DROP, OBSTACLE

MARGIN = 0.10             # the ground is closed so far around the points that were given: they, the map and the robot in it are not exact [m]


@dataclass(frozen=True)
class Area:
    name: str
    points: np.ndarray    # (n, 2)

    def sides(self) -> list[tuple[np.ndarray, np.ndarray]]:
        p = self.points
        return list(zip(p, np.roll(p, -1, 0) if len(p) > 2 else p[1:]))

    def contains(self, p) -> bool:
        """Only an area has an inside."""
        n = 0
        for a, b in self.sides() if len(self.points) > 2 else ():
            n += (a[1] > p[1]) != (b[1] > p[1]) and p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
        return n % 2 == 1

    def tangled(self) -> bool:
        """Whether two sides cross, because the corners are not in order. Such an area would have a hole."""
        def turn(a, b, c):
            return np.sign((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        s = self.sides()
        return any(turn(a, b, c) * turn(a, b, d) < 0 and turn(c, d, a) * turn(c, d, b) < 0 for k, (a, b) in enumerate(s) for c, d in s[k + 1:])

    def outline(self, step: float) -> np.ndarray:
        """Points on all sides, not more than `step` apart."""
        return np.concatenate([a + np.linspace(0, 1, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)[:, None] * (b - a) for a, b in self.sides()])


def covered(shape: tuple, origin: np.ndarray, cell: float, areas: list[Area], margin: float = MARGIN) -> np.ndarray | None:
    """Which cells of a grid belong to the areas, None if there are none."""
    shut = np.zeros(shape, bool)
    for area in areas:
        for p, q in (piece for side in area.sides() for piece in _pieces(*side)):
            s, x, y = _window(np.minimum(p, q) - margin, np.maximum(p, q) + margin, origin, cell, shape)
            d = q - p
            u = np.clip(((x - p[0]) * d[0] + (y - p[1])[:, None] * d[1]) / max(float(d @ d), 1e-12), 0, 1)
            shut[s] |= np.hypot(x - p[0] - u * d[0], (y - p[1])[:, None] - u * d[1]) <= margin
        if len(area.points) > 2:
            s, x, y = _window(area.points.min(0), area.points.max(0), origin, cell, shape)
            turns = np.zeros((len(y), len(x) + 1), np.uint8)          # where a row enters or leaves the area
            for a, b in area.sides():
                r = np.flatnonzero((a[1] > y) != (b[1] > y))
                if len(r) and len(x):
                    at = a[0] + (y[r] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
                    np.add.at(turns, (r, np.clip(np.ceil((at - x[0]) / cell), 0, len(x)).astype(int)), 1)
            shut[s] |= np.cumsum(turns, 1, dtype=np.uint8)[:, :-1] % 2 == 1
    return shut if shut.any() else None


def _pieces(a: np.ndarray, b: np.ndarray, longest: float = 2.0):
    """A slanting side is short enough for a small window around it."""
    p = a + np.linspace(0, 1, int(np.ceil(np.linalg.norm(b - a) / longest)) + 1)[:, None] * (b - a)
    return zip(p[:-1], p[1:])


def _window(lo, hi, origin, cell: float, shape: tuple):
    """The part of the grid between two corners: its slices and the centres of its columns and rows."""
    i = np.clip(np.floor((lo - origin) / cell).astype(int), 0, shape[::-1])
    j = np.maximum(i, np.clip(np.floor((hi - origin) / cell).astype(int) + 1, 0, shape[::-1]))
    return np.s_[i[1]:j[1], i[0]:j[0]], origin[0] + (np.arange(i[0], j[0]) + 0.5) * cell, origin[1] + (np.arange(i[1], j[1]) + 0.5) * cell


def close(state: np.ndarray, origin: np.ndarray, cell: float, areas: list[Area], margin: float = MARGIN) -> np.ndarray | None:
    """Closes the areas on a grid, in place. What is an obstacle stays one. Returns `covered`."""
    shut = covered(state.shape, origin, cell, areas, margin)
    if shut is not None:
        state[shut & (state != OBSTACLE)] = DROP
    return shut


class NoGo:
    """The areas of one map. Every corner belongs to the keyframe from which it was marked, and moves with it: where the robot has
    passed twice, the nearest one may be of the other pass, and lie elsewhere after a loop closure."""

    def __init__(self):
        self._areas: list[tuple[Area, np.ndarray]] = []            # with the keyframe of every corner

    def areas(self) -> list[Area]:
        return [a for a, _ in self._areas]

    def add(self, name: str, points, places: np.ndarray) -> None:
        """`places`: where the keyframes are (n, 2). Before the first one is complete the points belong to that one."""
        p = np.array(points, float)
        owner = np.linalg.norm(p[:, None] - places, axis=2).argmin(1) if len(places) else np.zeros(len(p), int)
        self._areas.append((Area(self._free(name), p), owner))

    def remove(self, name: str) -> bool:
        n = len(self._areas)
        self._areas = [x for x in self._areas if x[0].name != name]
        return len(self._areas) < n

    def _free(self, name: str) -> str:
        """A name that is not in use yet."""
        used, out, k = {a.name for a in self.areas()}, name, 2
        while out in used:
            out, k = f"{name} ({k})", k + 1
        return out

    def reanchor(self, corrections: list[np.ndarray]) -> None:
        C = np.asarray(corrections, float)

        def moved(p, owner):
            T = C[np.clip(owner, 0, len(C) - 1)]
            return np.einsum("nij,nj->ni", T[:, :2, :2], p) + T[:, :2, 3]
        if len(C):
            self._areas = [(Area(a.name, moved(a.points, o)), o) for a, o in self._areas]

    def join(self, other: "NoGo", shift: int) -> None:
        """Takes over the areas of another map in the same frame, whose keyframe numbers have grown by `shift`."""
        for a, o in other._areas:
            self._areas.append((Area(self._free(a.name), a.points), o + shift))

    def arrays(self) -> dict[str, np.ndarray]:
        return {"names": np.array([a.name for a, _ in self._areas], str), "sizes": np.array([len(o) for _, o in self._areas], np.int64),
                "points": np.concatenate([np.zeros((0, 2)), *(a.points for a, _ in self._areas)]),
                "owner": np.concatenate([np.zeros(0, np.int64), *(o for _, o in self._areas)])}

    @classmethod
    def from_arrays(cls, a) -> "NoGo":
        m, ends = cls(), np.cumsum(a["sizes"])[:-1]
        if len(a["sizes"]):
            m._areas = [(Area(str(n), p.copy()), o.copy()) for n, p, o in zip(a["names"], np.split(a["points"], ends), np.split(a["owner"], ends))]
        return m


class Fence:
    """The areas in the frame of the odometry. It is replaced as a whole when the map has news, and never modified."""

    HEIGHTS = np.array([0.2, 0.5, 0.8, 1.1], np.float32)      # of the returns on one post; the safety gate wants to see four [m]
    REACH = 4.5                                               # the gate does not look further [m]

    def __init__(self, areas: list[Area], T_odom_map: np.ndarray):
        self.areas = [Area(a.name, transform(T_odom_map, np.column_stack([a.points, np.zeros(len(a.points))]))[:, :2]) for a in areas]
        self._posts = np.concatenate([np.zeros((0, 2)), *(a.outline(0.05) for a in self.areas)])

    def on(self, view):
        """The local map with the areas closed on it."""
        if not self.areas:
            return view
        from realtime import _core          # not at the top: machines that only serve a model read `Area` and have no compiled core

        c, state = view.config.cell, view.state.copy()
        shut = close(state, view.grid_origin, c, self.areas)
        if shut is None:
            return view
        gap = np.maximum(0, (_core.distance_transform(shut.astype(np.uint8)) - 0.5) * c).astype(np.float32)
        return replace(view, state=state, esdf=np.minimum(view.esdf, gap))

    def points(self, T_odom_body: np.ndarray) -> np.ndarray:
        """What the safety gate has to see: a row of posts along every border, in the body frame, z above the ground."""
        d = self._posts - T_odom_body[:2, 3]
        d, yaw = d[np.abs(d).max(1, initial=0) < self.REACH], yaw_of(T_odom_body)
        c, s = np.cos(yaw), np.sin(yaw)
        xy = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])
        return np.column_stack([np.tile(xy, (len(self.HEIGHTS), 1)), np.repeat(self.HEIGHTS, len(xy))]).astype(np.float32)

    def inside(self, p: np.ndarray) -> str:
        """Name of the area in which a point lies."""
        return next((a.name for a in self.areas if a.contains(p)), "")
