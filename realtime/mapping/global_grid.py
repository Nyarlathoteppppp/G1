"""Persistent 2D navigation map, composed from per-keyframe patches of the local map.

A patch is the local map at the moment a keyframe was closed, stored at full resolution on the axes of the
odometry frame together with the keyframe pose. Composition looks up, for every map cell, the patch cell
that covers it: without a loop correction this is an exact copy, with a correction it is a nearest-cell
rotation that cannot tear walls. A loop closure therefore only recomposes the grid; no sensor data is
touched. Later visits override earlier ones close to the robot, which is how opened doors, moved furniture
and other changes enter the map. What stands in the way right now counts from as far as the local map reaches.
"""
from __future__ import annotations

import zlib
from dataclasses import dataclass, replace

import numpy as np

from realtime import _core
from realtime.geometry import inv, yaw_of

from .cells import DROP, FREE, OBSTACLE, UNKNOWN
from .no_go import close

_NO_HEIGHT = -32768


@dataclass
class Patch:
    keyframe: int
    origin: np.ndarray        # lower corner in the odometry frame [m], a multiple of the cell size
    shape: tuple
    center: np.ndarray        # robot position in the odometry frame [m]
    T_kf_odom: np.ndarray     # inverse odometry pose of the keyframe
    state: bytes              # zlib, uint8
    height: bytes             # zlib, int16 centimetres in the odometry frame

    def layers(self) -> tuple[np.ndarray, np.ndarray]:
        s = np.frombuffer(zlib.decompress(self.state), np.uint8).reshape(self.shape)
        h = np.frombuffer(zlib.decompress(self.height), np.int16).reshape(self.shape)
        return s, h

    @property
    def nbytes(self) -> int:
        return len(self.state) + len(self.height) + 200


class GlobalGrid:
    def __init__(self, cell: float = 0.05, override_radius: float = 4.5, rim: float = 4.0):
        self.cell, self.override_radius, self.rim = cell, override_radius, rim
        self.patches: dict[int, Patch] = {}
        self.state = np.zeros((0, 0), np.uint8)
        self.ground = np.zeros((0, 0), np.float32)
        self._o = np.zeros(2, int)       # lower corner in cells
        self.version = 0

    @property
    def origin(self) -> np.ndarray:
        return self._o * self.cell

    # ---- patches ------------------------------------------------------------------------------
    def make_patch(self, keyframe: int, local: _core.LocalMap, T_odom_kf: np.ndarray, compress: bool = True) -> Patch:
        if abs(local.config.cell - self.cell) > 1e-9:
            raise ValueError("the global grid must use the cell size of the local map")
        s = local.state
        yy, xx = np.nonzero(s)
        if not len(yy):
            return Patch(keyframe, np.zeros(2), (0, 0), T_odom_kf[:2, 3].copy(), inv(T_odom_kf), zlib.compress(b""), zlib.compress(b""))
        y0, y1, x0, x1 = yy.min(), yy.max() + 1, xx.min(), xx.max() + 1
        s = s[y0:y1, x0:x1]
        g = local.ground[y0:y1, x0:x1]
        with np.errstate(invalid="ignore"):
            h = np.where(np.isfinite(g) & (s == FREE), np.clip(np.nan_to_num(g) * 100, -32000, 32000), _NO_HEIGHT).astype(np.int16)
        level = 1 if compress else 0
        return Patch(keyframe, np.asarray(local.grid_origin) + np.array([x0, y0]) * self.cell, s.shape, T_odom_kf[:2, 3].copy(), inv(T_odom_kf),
                     zlib.compress(np.ascontiguousarray(s).tobytes(), level), zlib.compress(h.tobytes(), level))

    def add(self, patch: Patch, T_map_kf: np.ndarray) -> None:
        self.patches[patch.keyframe] = patch
        self._stamp(patch, T_map_kf @ patch.T_kf_odom)
        self.version += 1

    def recompose(self, poses: list[np.ndarray]) -> None:
        """Rebuilds the grid after the keyframe poses have changed."""
        self.state, self.ground, self._o = np.zeros((0, 0), np.uint8), np.zeros((0, 0), np.float32), np.zeros(2, int)
        for k, p in self.patches.items():        # oldest first, new observations win
            if k < len(poses):
                self._stamp(p, poses[k] @ p.T_kf_odom)
        self.version += 1

    def join(self, other: "GlobalGrid", shift: int, poses: list[np.ndarray]) -> None:
        """Takes over the patches of an older map in the same frame, whose keyframe numbers have grown by `shift`."""
        self.patches = {k + shift: replace(p, keyframe=k + shift) for k, p in other.patches.items()} | self.patches
        self.recompose(poses)

    # ---- composition --------------------------------------------------------------------------
    def covers(self, p: np.ndarray) -> bool:
        x, y = np.floor((np.asarray(p, float) - self.origin) / self.cell)
        return bool(0 <= x < self.state.shape[1] and 0 <= y < self.state.shape[0])

    def _grow(self, lo: np.ndarray, hi: np.ndarray) -> None:
        """Makes sure that the box [lo, hi] (metres) is covered."""
        a, b = np.floor(lo / self.cell).astype(int), np.ceil(hi / self.cell).astype(int) + 1
        h, w = self.state.shape
        if h:
            end = self._o + [w, h]
            if (a >= self._o).all() and (b <= end).all():
                return
            extra = int(6.0 / self.cell)
            a = np.where(a < self._o, a - extra, self._o)
            b = np.where(b > end, b + extra, end)
        s = np.zeros((b[1] - a[1], b[0] - a[0]), np.uint8)
        g = np.full(s.shape, np.nan, np.float32)
        if h:
            d = self._o - a
            s[d[1]:d[1] + h, d[0]:d[0] + w] = self.state
            g[d[1]:d[1] + h, d[0]:d[0] + w] = self.ground
        self.state, self.ground, self._o = s, g, a

    def _stamp(self, p: Patch, T_map_odom: np.ndarray, state=None, ground=None) -> None:
        if not p.shape[0]:
            return
        s, hcm = p.layers()
        live = state is not None
        size = np.array([p.shape[1], p.shape[0]]) * self.cell
        yaw = yaw_of(T_map_odom)
        c, n = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, -n], [n, c]])
        corners = np.array([[0, 0], [size[0], 0], [0, size[1]], size]) + p.origin
        q = corners @ R.T + T_map_odom[:2, 3]
        lo, hi = q.min(0), q.max(0)
        if state is None:
            self._grow(lo - self.rim, hi + self.rim)
            state, ground = self.state, self.ground
        a, b = np.round(lo / self.cell - 0.499).astype(int), np.round(hi / self.cell + 0.499).astype(int)
        ax, ay = np.arange(a[0], b[0]), np.arange(a[1], b[1])
        # Map cell centres expressed in the odometry frame, then the patch cell that contains them.
        mx, my = (ax + 0.5) * self.cell - T_map_odom[0, 3], (ay + 0.5) * self.cell - T_map_odom[1, 3]
        ox = c * mx[None, :] + n * my[:, None]
        oy = -n * mx[None, :] + c * my[:, None]
        ix, iy = np.floor((ox - p.origin[0]) / self.cell + 1e-6).astype(int), np.floor((oy - p.origin[1]) / self.cell + 1e-6).astype(int)
        ok = (ix >= 0) & (iy >= 0) & (ix < p.shape[1]) & (iy < p.shape[0])
        new = np.zeros(ok.shape, np.uint8)
        new[ok] = s[iy[ok], ix[ok]]
        near = np.square(ox - p.center[0]) + np.square(oy - p.center[1]) < self.override_radius ** 2
        w = np.s_[ay[0] - self._o[1]:ay[-1] + 1 - self._o[1], ax[0] - self._o[0]:ax[-1] + 1 - self._o[0]]
        old = state[w]
        m = (new != UNKNOWN) & (near | (old == UNKNOWN) | (new == OBSTACLE if live else False))
        old[m] = new[m]
        hh = np.full(ok.shape, _NO_HEIGHT, np.int16)
        hh[ok] = hcm[iy[ok], ix[ok]]
        m &= hh != _NO_HEIGHT
        ground[w][m] = hh[m] * 0.01 + T_map_odom[2, 3]

    def snapshot(self, live: Patch | None = None, T_map_odom: np.ndarray | None = None, include=(), closed=()) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(state, esdf, origin) with the current local map on top, ready for planning. `closed`: areas of `no_go.NoGo`.

        The grid always keeps a wide unknown rim around everything known and around the points in `include`.
        Without it a wall that reaches the border of the grid would look like a dead end."""
        for p in include:
            self._grow(np.asarray(p, float) - self.rim, np.asarray(p, float) + self.rim)
        if live is not None and live.shape[0]:
            reach = float(np.hypot(*live.shape)) * self.cell + self.rim
            c = (T_map_odom @ np.array([*live.center, 0.0, 1.0]))[:2]
            self._grow(c - reach, c + reach)
            state = self.state.copy()
            self._stamp(live, T_map_odom, state, self.ground.copy())
        else:
            state = self.state.copy()
        state = fill_pinholes(state)
        if closed:
            close(state, self.origin, self.cell, closed)
        blocked = (state >= OBSTACLE).astype(np.uint8)
        esdf = np.maximum(0, (_core.distance_transform(blocked) - 0.5) * self.cell).astype(np.float32)
        return state, esdf, self.origin

    # ---- storage ------------------------------------------------------------------------------
    def arrays(self) -> dict[str, np.ndarray]:
        """All patches as plain arrays, for `np.savez`. The composed grid is rebuilt from them."""
        ps = list(self.patches.values())
        blobs = [b for p in ps for b in (p.state, p.height)]
        return {"keyframe": np.array([p.keyframe for p in ps], np.int64), "origin": np.array([p.origin for p in ps]).reshape(-1, 2),
                "shape": np.array([p.shape for p in ps], np.int64).reshape(-1, 2), "center": np.array([p.center for p in ps]).reshape(-1, 2),
                "T_kf_odom": np.array([p.T_kf_odom for p in ps]).reshape(-1, 4, 4), "size": np.array([len(b) for b in blobs], np.int64),
                "data": np.frombuffer(b"".join(blobs), np.uint8), "cell": np.array(self.cell)}

    @classmethod
    def from_arrays(cls, a, poses: list[np.ndarray]) -> "GlobalGrid":
        g = cls(float(a["cell"]))
        data, at = a["data"].tobytes(), np.concatenate([[0], np.cumsum(a["size"])])
        for i, k in enumerate(a["keyframe"]):
            state, height = data[at[2 * i]:at[2 * i + 1]], data[at[2 * i + 1]:at[2 * i + 2]]
            g.patches[int(k)] = Patch(int(k), a["origin"][i], tuple(int(v) for v in a["shape"][i]), a["center"][i], a["T_kf_odom"][i], state, height)
        g.recompose(poses)
        return g

    @property
    def nbytes(self) -> int:
        return self.state.nbytes + self.ground.nbytes + sum(p.nbytes for p in self.patches.values())


def fill_pinholes(state: np.ndarray) -> np.ndarray:
    """Marks isolated unseen cells as free when their surroundings are free. Sparse LiDAR returns leave
    single unknown cells on open floor; anything larger than one cell stays unknown."""
    u = state == UNKNOWN
    if not u.any() or min(state.shape) < 3:
        return state

    def count(m: np.ndarray) -> np.ndarray:
        a = np.pad(m.astype(np.uint8), 1)
        r = a[:, :-2] + a[:, 1:-1] + a[:, 2:]
        return r[:-2] + r[1:-1] + r[2:] - a[1:-1, 1:-1]

    out = state.copy()
    out[u & (count(state == FREE) >= 5) & (count(state >= OBSTACLE) == 0)] = FREE
    return out
