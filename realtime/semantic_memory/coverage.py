"""Which surfaces the camera has looked at, and where to stand to see the others.

The LiDAR sees all around and through every open door, the camera sees a quarter of that. A room is therefore long finished
for the planner when the detector knows one corner of it. A search by name is only complete when every mapped surface has
been in a picture, from a distance at which things can be recognised.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from realtime.geometry import inv, transform, wrap
from realtime.mapping.global_grid import FREE, OBSTACLE

from .depth import View


@dataclass
class CoverageConfig:
    distance: float = 4.5            # from further away things are not recognised reliably [m]
    heights: tuple = (0.4, 1.0)      # of a surface above the ground, one of them has to be in the picture [m]
    stop_short: float = 0.35         # a line of sight may end this far in front of a surface [m]
    fov: float = 1.3                 # for planning, a little less than the camera has [rad]
    spacing: float = 0.5             # between the places that are compared [m]
    clearance: float = 0.42          # room for a turn on the spot, the hands reach 0.41 [m]
    comfortable: float = 0.55        # with less room the body has to be kept in the middle, and a turn takes longer: ...
    squeeze: float = 20.0            # ... by this much for 0.1 m less, four times that for 0.2 m [s]
    grain: float = 0.15              # surfaces are judged in pieces of this length [m]
    min_gain: float = 0.5            # unseen surface that is worth a stop [m]
    most: float = 8.0                # what one picture can show at best [m]
    speed: float = 0.4               # for the time that a view costs [m/s] ...
    turn_rate: float = 0.5           # ... [rad/s] ...
    stop: float = 3.0                # ... for slowing down and for the answer of the detector [s]
    room: float = 8.0                # surface that is expected behind a frontier of the LiDAR map [m] ...
    room_time: float = 10.0          # ... and the time to look at it [s]

    def rate(self, frontier_way: float) -> float:
        """Surface per second that a walk to a frontier promises [m/s]."""
        return self.room / (frontier_way / self.speed + self.room_time)


class Looked:
    """Surface cells that have been in a picture, and when. They belong to keyframes, like the things in `objects.py`."""

    def __init__(self, cell: float = 0.05):
        self.cell = cell
        self.xy, self.owner, self.t = np.zeros((0, 2)), np.zeros(0, np.int32), np.zeros(0)

    def __len__(self) -> int:
        return len(self.xy)

    def add(self, xy: np.ndarray, owner: int, t: float) -> None:
        self._set(np.concatenate([self.xy, xy]), np.concatenate([self.owner, np.full(len(xy), owner, np.int32)]), np.concatenate([self.t, np.full(len(xy), t)]))

    def _set(self, xy: np.ndarray, owner: np.ndarray, t: np.ndarray) -> None:
        """Keeps the last entry of every cell."""
        k = np.floor(xy / self.cell).astype(np.int64)
        i = np.sort(len(k) - 1 - np.unique(((k[:, 0] << 32) + k[:, 1])[::-1], return_index=True)[1])
        self.xy, self.owner, self.t = xy[i], owner[i], t[i]

    def mask(self, shape: tuple, origin: np.ndarray, since: float = -np.inf) -> np.ndarray:
        """Cells of a grid that have been looked at after `since`, and their neighbours: walls grow by a cell or two when more
        scans come in."""
        import cv2

        m = np.zeros(shape, np.uint8)
        k = np.floor((self.xy[self.t > since] - origin) / self.cell).astype(int)
        k = k[(k >= 0).all(1) & (k[:, 0] < shape[1]) & (k[:, 1] < shape[0])]
        m[k[:, 1], k[:, 0]] = 1
        return cv2.dilate(m, np.ones((5, 5), np.uint8)) > 0

    def reanchor(self, corrections: np.ndarray) -> None:
        if len(self) and len(corrections):
            T = corrections[np.clip(self.owner, 0, len(corrections) - 1)]
            self._set(np.einsum("nij,nj->ni", T[:, :2, :2], self.xy) + T[:, :2, 3], self.owner, self.t)

    def join(self, other: "Looked", shift: int) -> None:
        """Takes over the cells of an older map in the same frame. Their time is 0, see `ObjectMap.join`."""
        self._set(np.concatenate([other.xy, self.xy]), np.concatenate([other.owner + shift, self.owner]).astype(np.int32), np.concatenate([0 * other.t, self.t]))

    def arrays(self) -> dict[str, np.ndarray]:
        return {"looked_xy": self.xy, "looked_owner": self.owner, "looked_t": self.t}

    @classmethod
    def from_arrays(cls, a) -> "Looked":
        out = cls()
        if "looked_xy" in a:
            out.xy, out.owner, out.t = np.array(a["looked_xy"], float).reshape(-1, 2), np.array(a["looked_owner"], np.int32), np.array(a["looked_t"], float)
        return out


def surfaces(state: np.ndarray, origin: np.ndarray, cell: float, hidden: np.ndarray | None = None) -> np.ndarray:
    """(N, 2) centres of the obstacle cells that border on free ground. `hidden`: cells to leave out."""
    import cv2

    m = (state == OBSTACLE) & (cv2.dilate((state == FREE).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    y, x = np.nonzero(m if hidden is None else m & ~hidden)
    return (np.column_stack([x, y]) + 0.5) * cell + origin


def in_picture(view: View, T_map_view: np.ndarray, xy: np.ndarray, ground: float, color, cfg: CoverageConfig) -> np.ndarray:
    """(N,) which surface cells a picture shows: inside the image, near enough and with nothing of the map in between.
    `T_map_view`: optical axes, z forward. `ground`: its height around the camera [m]."""
    out, eye, (rows, cols) = np.zeros(len(xy), bool), T_map_view[:3, 3], view.patch_valid.shape
    near = np.flatnonzero(np.linalg.norm(xy - eye[:2], axis=1) < cfg.distance)
    for h in cfg.heights:
        k = near[~out[near]]
        p = np.column_stack([xy[k], np.full(len(k), ground + h)]).astype(np.float32)
        q = transform(inv(T_map_view), p)
        z = np.maximum(q[:, 2], 1e-3)
        u, v = (view.K[0, 0] * q[:, 0] / z + view.K[0, 2] + 0.5) / view.patch, (view.K[1, 1] * q[:, 1] / z + view.K[1, 2] + 0.5) / view.patch
        i = np.flatnonzero((q[:, 2] > 0.2) & (u >= 0) & (v >= 0) & (u < cols) & (v < rows))
        i = i[view.patch_valid[v[i].astype(int), u[i].astype(int)]]
        i = i[color.first_solid(eye, p[i], cfg.stop_short, 2) < 0]
        out[k[i]] = True
    return out


@dataclass
class ViewPlace:
    position: np.ndarray
    yaw: float
    gain: float                      # unseen surface in the picture [m]
    rate: float                      # the same per second that it takes [m/s]
    points: np.ndarray               # (n, 2) unseen surface that should be visible from there
    room: float = np.inf             # distance to the next obstacle [m]


def next_view(unseen: np.ndarray, state: np.ndarray, esdf: np.ndarray, origin: np.ndarray, cell: float, travel: np.ndarray, start: np.ndarray, yaw: float,
              ground: float, eye_height: float, color, cfg: CoverageConfig) -> ViewPlace | None:
    """The place from which a picture shows most unseen surface for the time it takes. `unseen` (N, 2): surface cells that
    have not been looked at. `travel`: `_core.cost_to_go` from the robot, which stands at `start` and looks along `yaw`."""
    c = cfg
    if not len(unseen):
        return None
    _, group, count = np.unique(np.floor(unseen / c.grain).astype(int), axis=0, return_inverse=True, return_counts=True)
    group = group.ravel()
    pts = np.column_stack([np.bincount(group, unseen[:, k]) / count for k in (0, 1)])
    length = np.minimum(count * cell, c.grain)
    n = max(1, int(round(c.spacing / cell)))         # the roomiest cell of every square of n x n: a hallway may lie between fixed points
    h, w = state.shape[0] // n, state.shape[1] // n
    square = np.where((state == FREE) & np.isfinite(travel), esdf, -1.0)[:h * n, :w * n].reshape(h, n, w, n).swapaxes(1, 2).reshape(h, w, n * n)
    y, x = np.nonzero(square.max(2) >= c.clearance)
    k = square[y, x].argmax(1)
    y, x = y * n + k // n, x * n + k % n
    places, way, room = (np.column_stack([x, y]) + 0.5) * cell + origin, travel[y, x], esdf[y, x]
    here = np.asarray(start, float)[:2]
    i, j = np.floor((here - origin) / cell).astype(int)
    if esdf[j, i] >= c.clearance:                    # where the robot stands a turn needs the same room, it may be in a door
        places, way, room = np.vstack([here, places]), np.concatenate([[0.0], way]), np.concatenate([[esdf[j, i]], room])
    best = None
    for i in np.argsort(way, kind="stable"):
        time = c.stop + float(way[i]) / c.speed
        if best is not None and min(c.most, length.sum()) / time <= best.rate:
            break                                    # no place further away can be better
        q = places[i]
        d = np.linalg.norm(pts - q, axis=1)
        near = np.flatnonzero((d < c.distance) & (d > 0.6))
        if length[near].sum() < c.min_gain:
            continue
        eye, seen = np.array([*q, ground + eye_height]), np.zeros(len(near), bool)
        for h in c.heights:
            k = np.flatnonzero(~seen)
            seen[k] = color.first_solid(eye, np.column_stack([pts[near[k]], np.full(len(k), ground + h)]).astype(np.float32), c.stop_short, 2) < 0
        near = near[seen]
        if length[near].sum() < c.min_gain:
            continue
        a = np.arctan2(pts[near, 1] - q[1], pts[near, 0] - q[0])
        direction, inside = _best_direction(a, length[near], c.fov)
        gain = float(length[near[inside]].sum())
        time += abs(float(wrap(direction - yaw))) / c.turn_rate if way[i] < 1.0 else 0.0       # a longer way has its own turns
        time += c.squeeze * (max(0.0, c.comfortable - float(room[i])) / 0.1) ** 2
        if gain >= c.min_gain and (best is None or min(gain, c.most) / time > best.rate):
            best = ViewPlace(q, direction, gain, min(gain, c.most) / time, pts[near[inside]], float(room[i]))
    return best


def _best_direction(angles: np.ndarray, weight: np.ndarray, fov: float) -> tuple[float, np.ndarray]:
    """Middle of the window of width `fov` with the largest sum, and the indices inside it."""
    o = np.argsort(angles)
    a = np.concatenate([angles[o], angles[o] + 2 * np.pi])
    total = np.concatenate([[0.0], np.cumsum(np.tile(weight[o], 2))])
    n = len(o)
    end = np.minimum(np.searchsorted(a, a[:n] + fov, side="right"), np.arange(n) + n)
    i = int(np.argmax(total[end] - total[np.arange(n)]))
    return float(wrap((a[i] + a[end[i] - 1]) / 2)), o[np.arange(i, end[i]) % n]
