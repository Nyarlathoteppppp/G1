"""Keyframe back end: loop closure, relocalisation and reuse of stored maps.

The odometry never waits for this module and is never moved by it. A loop closure only changes
T_map_odom and the keyframe poses; planners keep working in the odometry frame, the coloured map is
re-anchored by the per-keyframe corrections returned from `optimize`.
"""
from __future__ import annotations

import heapq
import json
from copy import copy
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.geometry import inv, rotation_angle, transform, yaw_of

from .consistency import Consistency, ConsistencyCheck

_CLOUD_SCALE = 0.004  # keyframe clouds are stored as int16 with this resolution [m]


@dataclass
class BackendConfig:
    keyframe_distance: float = 1.0      # [m]
    keyframe_angle: float = 0.6         # [rad]
    cloud_leaf: float = 0.12            # [m]
    cloud_range: float = 25.0           # [m]
    # Loop closure
    loop_min_travel: float = 12.0       # path length between the two visits [m]
    loop_radius: float = 2.5            # search radius, grows with drift_rate * travel [m]
    drift_rate: float = 0.01
    loop_neighbours: int = 3            # keyframes on each side that form the target submap
    loop_inlier: float = 0.62           # share of points that must agree
    loop_localizability: float = 0.02   # weakest direction of the match
    loop_every: int = 2                 # try every n-th keyframe
    # Odometry edges
    odom_sigma_rot: float = 0.0015      # per keyframe step [rad]
    odom_sigma_pos: float = 0.01        # per keyframe step [m]
    odom_drift: float = 0.003           # share of the way; 1.3 m after 480 m with a real G1
    loop_sigma_rot: float = 0.002
    loop_sigma_pos: float = 0.01
    gravity_sigma: float = 0.006        # roll and pitch are observed by gravity [rad]
    min_correction: float = 0.03        # the map is left alone until some part of it is off by this; half a voxel [m]
    correction_lever: float = 8.0       # distance from a keyframe at which a turn is judged [m]
    # Relocalisation
    bev_cell: float = 0.25              # [m]
    bev_yaw_steps: int = 90
    reloc_candidates: int = 8
    reloc_inlier: float = 0.60
    reloc_margin: float = 0.06          # the runner-up at a different place must be this much worse


@dataclass
class Keyframe:
    id: int
    t: float
    T_odom_imu: np.ndarray
    T_map_imu: np.ndarray
    cloud: np.ndarray                   # int16, keyframe IMU frame
    travel: float                       # path length so far [m]
    session: int = 0

    def points(self) -> np.ndarray:
        return self.cloud.astype(np.float32) * _CLOUD_SCALE


@dataclass
class LoopResult:
    i: int
    j: int
    accepted: bool
    inlier_ratio: float
    localizability: float
    shift: float                        # correction implied by the match [m]
    rotation: float                     # [rad]
    T_ij: np.ndarray = field(repr=False, default=None)


@dataclass
class RelocResult:
    ok: bool
    T_map_imu: np.ndarray
    inlier_ratio: float
    runner_up: float
    candidates: int
    refused: int = 0                    # good matches that contradict the map, see `consistency.py`
    place: Consistency | None = None    # of the pose above


class MapBackend:
    def __init__(self, config: BackendConfig | None = None):
        self.cfg = config or BackendConfig()
        self.keyframes: list[Keyframe] = []
        self.edges: list[tuple] = []
        self.session = 0                  # number of the running session among the keyframes
        self._parts: list[np.ndarray] = []
        self._part_poses: list[np.ndarray] = []
        self._last_T: np.ndarray | None = None
        self._travel = 0.0
        self._T_map_odom = np.eye(4)
        self._newest: int | None = None   # last keyframe of the running session
        self._fixed = 0                   # keyframe that stays in its place when the graph is optimised
        self._reference_bev = None
        self._relative = (None, np.zeros(0))

    # ---- frames -------------------------------------------------------------------------------
    @property
    def T_map_odom(self) -> np.ndarray:
        return self._T_map_odom

    @property
    def current_id(self) -> int:
        """Keyframe id that owns points observed now (the keyframe being accumulated)."""
        return len(self.keyframes)

    # ---- input --------------------------------------------------------------------------------
    def add_scan(self, t: float, T_odom_imu: np.ndarray, points_imu: np.ndarray, drift: float = 0.0) -> Keyframe | None:
        """Collects a scan; returns the new keyframe when the robot has moved far enough.

        `drift`: position error since the last keyframe that the odometry knows it cannot see [m]. It loosens the
        edge, so that a later loop closure puts the correction there instead of bending good parts of the map."""
        c = self.cfg
        if self._last_T is not None:
            self._travel += float(np.linalg.norm(T_odom_imu[:3, 3] - self._last_T[:3, 3]))
        self._last_T = T_odom_imu
        d2 = np.einsum("ij,ij->i", points_imu, points_imu)
        self._parts.append(_core.voxel_filter(points_imu[d2 < c.cloud_range ** 2], c.cloud_leaf))
        self._part_poses.append(T_odom_imu)
        start = self._part_poses[0]
        rel = inv(start) @ T_odom_imu
        if np.linalg.norm(rel[:3, 3]) < c.keyframe_distance and rotation_angle(rel[:3, :3]) < c.keyframe_angle:
            if len(self._parts) > 40:  # standing still: keep the freshest scans only
                del self._parts[1:21], self._part_poses[1:21]
            return None
        return self.close_keyframe(t, drift)

    def close_keyframe(self, t: float, drift: float = 0.0) -> Keyframe | None:
        """Makes a keyframe of the scans collected since the last one. None if there are none."""
        if not self._part_poses:
            return None
        T = self._part_poses[-1]
        Ti = inv(T)
        cloud = np.concatenate([transform(Ti @ P, p) for P, p in zip(self._part_poses, self._parts)])
        cloud = _core.voxel_filter(cloud, self.cfg.cloud_leaf)
        cloud = cloud[np.abs(cloud).max(1) < 32000 * _CLOUD_SCALE]
        kf = Keyframe(len(self.keyframes), t, T.copy(), self._T_map_odom @ T, np.round(cloud / _CLOUD_SCALE).astype(np.int16),
                      self._travel, self.session)
        if self._newest is not None:
            prev = self.keyframes[self._newest]
            step = max(1.0, (kf.travel - prev.travel) / self.cfg.keyframe_distance)
            self.edges.append((prev.id, kf.id, inv(prev.T_odom_imu) @ T, self.cfg.odom_sigma_rot * step ** 0.5,
                               float(np.hypot(self.cfg.odom_sigma_pos * step ** 0.5, drift)), False))
        elif self.keyframes:
            self._tie(kf, self.keyframes)
        self.keyframes.append(kf)
        self._newest = kf.id
        self._parts, self._part_poses = [], []
        return kf

    def _tie(self, kf: Keyframe, others: list[Keyframe]) -> None:
        """Connects a keyframe with the nearest one of another map, or the graph would fall apart."""
        o = min(others, key=lambda o: np.linalg.norm(o.T_map_imu[:3, 3] - kf.T_map_imu[:3, 3]))
        self.edges.append((o.id, kf.id, inv(o.T_map_imu) @ kf.T_map_imu, 0.01, 0.05, False))

    # ---- loop closure -------------------------------------------------------------------------
    def _submap(self, ids) -> _core.Submap:
        s = _core.Submap()
        for i in ids:
            s.add(self.keyframes[i].points(), self.keyframes[i].T_map_imu)
        return s

    def _source(self, kf: Keyframe, back: int = 2) -> np.ndarray:
        parts = [kf.points()]
        for i in range(max(0, kf.id - back), kf.id):
            o = self.keyframes[i]
            if o.session == kf.session:
                parts.append(transform(inv(kf.T_odom_imu) @ o.T_odom_imu, o.points()))
        return np.concatenate(parts)

    def detect_loop(self, kf: Keyframe) -> LoopResult | None:
        """Matches a keyframe against the closest old place. Expensive (tens of ms), call from the back-end thread."""
        c = self.cfg
        if kf.id % c.loop_every:
            return None
        p = kf.T_map_imu[:3, 3]
        best, best_d = None, np.inf
        for o in self.keyframes[:kf.id]:
            travel = kf.travel - o.travel if o.session == kf.session else np.inf
            if travel < c.loop_min_travel:
                continue
            d = float(np.linalg.norm(o.T_map_imu[:3, 3] - p))
            radius = c.loop_radius + c.drift_rate * (0.0 if np.isinf(travel) else travel)
            if d < radius and d < best_d:
                best, best_d = o, d
        if best is None:
            return None
        near = self.keyframes[max(0, best.id - c.loop_neighbours):min(kf.id, best.id + c.loop_neighbours + 1)]
        ids = [o.id for o in near if o.session == best.session and (o.session != kf.session or kf.travel - o.travel > c.loop_min_travel * 0.5)]
        a = _core.AlignConfig()
        a.gate_initial = 0.8
        r = self._submap(ids).align(self._source(kf), kf.T_map_imu, a)
        delta = inv(kf.T_map_imu) @ r.T
        shift, turn = float(np.linalg.norm(delta[:3, 3])), rotation_angle(delta[:3, :3])
        ok = r.converged and r.inlier_ratio >= c.loop_inlier and r.localizability[0] >= c.loop_localizability and shift < 2.0 and turn < 0.35
        res = LoopResult(best.id, kf.id, ok, r.inlier_ratio, float(r.localizability[0]), shift, turn, inv(best.T_map_imu) @ r.T)
        if ok:
            self.edges.append((best.id, kf.id, res.T_ij, c.loop_sigma_rot, c.loop_sigma_pos, True))
        return res

    def optimize(self) -> list[np.ndarray] | None:
        """Optimises all keyframes. Returns T_new * inv(T_old) per keyframe plus one entry for the open keyframe, or None when
        nothing would move by `min_correction`. Moving the map takes a second and merges neighbouring voxels, and a robot that
        walks back along a corridor closes a loop every few metres. The edges stay, so nothing is lost for the next time."""
        old, n, f = [k.T_map_imu for k in self.keyframes], len(self.keyframes), self._fixed
        poses, _ = _core.optimize_pose_graph(old[f:] + old[:f], [((i - f) % n, (j - f) % n, *e) for i, j, *e in self.edges], self.cfg.gravity_sigma)
        poses = list(poses[n - f:]) + list(poses[:n - f])       # the first one does not move
        if max(np.linalg.norm(n[:3, 3] - o[:3, 3]) + self.cfg.correction_lever * rotation_angle(n[:3, :3] @ o[:3, :3].T) for n, o in zip(poses, old)) < self.cfg.min_correction:
            return None
        for k, T in zip(self.keyframes, poses):
            k.T_map_imu = T
        out = [n @ inv(o) for n, o in zip(poses, old)]
        last = self.keyframes[self._newest]
        before = self._T_map_odom
        self._T_map_odom = last.T_map_imu @ inv(last.T_odom_imu)
        out.append(self._T_map_odom @ inv(before))
        self._reference_bev = None
        return out

    def relative_sigma(self) -> np.ndarray:
        """How well the place of every keyframe is known from the newest one: standard deviation of the position along the
        best chain of odometry steps and loop closures [m]. Something next to a keyframe is known as well as the keyframe."""
        key = (len(self.keyframes), len(self.edges))
        if self._relative[0] != key:
            near: list[list] = [[] for _ in self.keyframes]
            for i, j, T, _, sigma, loop in self.edges:
                way = 0.0 if loop else float(np.linalg.norm(T[:3, 3]))
                near[i].append((j, sigma ** 2, way)), near[j].append((i, sigma ** 2, way))
            out, queue = np.full(len(near), np.inf), [(0.0, 0.0, len(near) - 1 if self._newest is None else self._newest)] if near else []
            while queue:
                var, way, i = heapq.heappop(queue)
                if np.isfinite(out[i]):
                    continue
                out[i] = np.sqrt(var + (self.cfg.odom_drift * way) ** 2)
                for j, v, w in near[i]:
                    if not np.isfinite(out[j]):
                        heapq.heappush(queue, (var + v, way + w, j))
            self._relative = (key, out)
        return self._relative[1]

    # ---- relocalisation -----------------------------------------------------------------------
    def _structure(self, pts_level: np.ndarray, ground: float) -> np.ndarray:
        """Points on upright structure, the part of a view that identifies a place."""
        h = pts_level[:, 2] - ground
        return pts_level[(h > 0.35) & (h < 2.2), :2]

    @staticmethod
    def _ground_height(pts_level: np.ndarray) -> float:
        near = pts_level[np.linalg.norm(pts_level[:, :2], axis=1) < 6.0]
        if len(near) < 50:
            near = pts_level
        hist, edges = np.histogram(near[:, 2], bins=np.arange(-3.0, 1.0, 0.04))
        k = int(np.argmax(hist))
        return float(edges[k] + 0.02)

    def _build_reference(self, ids):
        from scipy.ndimage import maximum_filter

        cell = self.cfg.bev_cell
        xy, grounds = [], []
        for i in ids:
            k = self.keyframes[i]
            lev = transform(_level(k.T_map_imu), k.points())
            g = self._ground_height(lev)
            grounds.append((*k.T_map_imu[:2, 3], g + k.T_map_imu[2, 3]))
            s = self._structure(lev, g)
            c, n = np.cos(yaw_of(k.T_map_imu)), np.sin(yaw_of(k.T_map_imu))
            xy.append(s @ np.array([[c, n], [-n, c]]) + k.T_map_imu[:2, 3])
        xy = np.concatenate(xy)
        if not len(xy):                          # a wide hall, the walls are too far away
            xy = np.zeros((1, 2))
        margin = 30.0
        lo = xy.min(0) - margin
        size = np.ceil((xy.max(0) + margin - lo) / cell).astype(int)
        from scipy.fft import next_fast_len

        shape = tuple(int(next_fast_len(int(n), real=True)) for n in size[::-1])
        hist = np.zeros(shape, np.float32)
        ij = ((xy - lo) / cell).astype(int)
        np.add.at(hist, (ij[:, 1], ij[:, 0]), 1.0)
        occ = (hist >= 3).astype(np.float32)
        return maximum_filter(occ, 3) * 0.6 + occ * 0.4, lo, np.array(grounds)

    def relocalize(self, cloud_imu: np.ndarray, T_odom_imu: np.ndarray, ids=None, check: ConsistencyCheck | None = None) -> RelocResult:
        """Finds the pose of a gravity-aligned local cloud in the stored map without an initial guess.

        Roll and pitch come from the odometry. Position and yaw are searched exhaustively by correlating
        the bird's-eye view of upright structure, then verified by 3D registration. `check` throws out the poses at which
        the scan contradicts the map. Without it a robot outside the mapped area is often "found" at a wrong place.
        """
        from scipy import fft

        c = self.cfg
        ids = list(range(len(self.keyframes))) if ids is None else list(ids)
        if not ids:
            return RelocResult(False, np.eye(4), 0.0, 0.0, 0)
        if self._reference_bev is None or self._reference_bev[0] != tuple(ids):
            ref, lo, grounds = self._build_reference(ids)
            self._reference_bev = (tuple(ids), ref, lo, grounds, fft.rfft2(ref))
        _, ref, lo, grounds, F = self._reference_bev
        L = _level(T_odom_imu)
        lev = transform(L, cloud_imu)
        g = self._ground_height(lev)
        q = _core.voxel_filter(np.column_stack([self._structure(lev, g), np.zeros(len(self._structure(lev, g)))]).astype(np.float32), c.bev_cell)[:, :2]
        if len(q) < 30 or not ref.any():         # nothing upright here, or in the whole map
            return RelocResult(False, np.eye(4), 0.0, 0.0, 0)
        peaks = []
        for yaw in np.arange(c.bev_yaw_steps) * 2 * np.pi / c.bev_yaw_steps:
            cs, sn = np.cos(yaw), np.sin(yaw)
            r = q @ np.array([[cs, sn], [-sn, cs]])
            k = np.round(r / c.bev_cell).astype(int)
            t = np.zeros(ref.shape, np.float32)
            t[k[:, 1] % ref.shape[0], k[:, 0] % ref.shape[1]] = 1.0
            s = fft.irfft2(F * np.conj(fft.rfft2(t)), s=ref.shape)
            for _ in range(2):
                a = int(np.argmax(s))
                y, x = divmod(a, ref.shape[1])
                peaks.append((float(s[y, x]) / len(q), yaw, x, y))
                s[max(0, y - 4):y + 5, max(0, x - 4):x + 5] = -1
        peaks.sort(reverse=True)
        cand = []
        for score, yaw, x, y in peaks:
            p = lo + (np.array([x, y]) + 0.5) * c.bev_cell
            if all(np.linalg.norm(p - o[1]) > 1.0 or abs((yaw - o[2] + np.pi) % (2 * np.pi) - np.pi) > 0.2 for o in cand):
                cand.append((score, p, yaw))
            if len(cand) >= c.reloc_candidates:
                break
        found = []
        for score, p, yaw in cand:
            z = grounds[int(np.argmin(np.linalg.norm(grounds[:, :2] - p, axis=1))), 2] - g
            T0 = np.eye(4)
            cs, sn = np.cos(yaw), np.sin(yaw)
            T0[:3, :3] = np.array([[cs, -sn, 0], [sn, cs, 0], [0, 0, 1]]) @ L[:3, :3]
            T0[:3, 3] = [p[0], p[1], z]
            r = self.register(cloud_imu, T0, ids)
            found.append((r.inlier_ratio if r.converged else 0.0, r))
        found.sort(key=lambda f: -f[0])
        refused, place = 0, None
        if check is not None:
            good = [(s, r, check(r.T, cloud_imu, self.ground_at(r.T[:2, 3]))) for s, r in found if s >= c.reloc_inlier]
            best = next((f for f in good if f[2].ok), None)
            refused = sum(not k.ok for _, _, k in good)
            if best is None:
                return RelocResult(False, found[0][1].T, found[0][0], 0.0, len(cand), refused)
            place = best[2]
            others = [(s, r) for s, r, k in good if k is not place and (k.ok or k.ok_beside(place))]
            found = [best[:2]] + others + [f for f in found if f[0] < c.reloc_inlier]
        best = found[0]
        second = 0.0
        for s, r in found[1:]:
            d = inv(best[1].T) @ r.T
            if np.linalg.norm(d[:3, 3]) > 0.5 or rotation_angle(d[:3, :3]) > 0.15:
                second = s
                break
        ok = best[0] >= c.reloc_inlier and best[0] - second >= c.reloc_margin
        return RelocResult(ok, best[1].T, best[0], second, len(cand), refused, place)

    def register(self, cloud_imu: np.ndarray, T0: np.ndarray, ids=None):
        """Matches a cloud with the keyframes around a supposed pose."""
        ids = range(len(self.keyframes)) if ids is None else ids
        near = [i for i in ids if np.linalg.norm(self.keyframes[i].T_map_imu[:2, 3] - T0[:2, 3]) < 6.0] or list(ids)
        return self._submap(near[:: max(1, len(near) // 14)]).align(cloud_imu, T0)

    def ground_at(self, xy: np.ndarray) -> float:
        """Height of the ground in the map at the nearest keyframe that `relocalize` has searched [m]."""
        g = self._reference_bev[3]
        return float(g[int(np.argmin(np.linalg.norm(g[:, :2] - xy, axis=1))), 2])

    # ---- several maps -------------------------------------------------------------------------
    def recent_cloud(self, seconds: float = 2.0) -> tuple[np.ndarray, np.ndarray] | None:
        """Cloud accumulated for the open keyframe plus the previous one, in the current IMU frame."""
        if not self._part_poses:
            return None
        T = self._part_poses[-1]
        parts = [transform(inv(T) @ P, p) for P, p in zip(self._part_poses, self._parts)]
        if self._newest is not None:
            k = self.keyframes[self._newest]
            parts.append(transform(inv(T) @ k.T_odom_imu, k.points()))
        return _core.voxel_filter(np.concatenate(parts), self.cfg.cloud_leaf), T

    def move(self, T: np.ndarray) -> list[np.ndarray]:
        """Expresses the whole map in another frame. Returns corrections like `optimize`."""
        for k in self.keyframes:
            k.T_map_imu = T @ k.T_map_imu
        self._T_map_odom, self._reference_bev = T @ self._T_map_odom, None
        return [T] * (len(self.keyframes) + 1)

    def join(self, other: "MapBackend", hold: bool = False) -> int:
        """Takes over the keyframes of another map in the same frame, which must not be used any more. The own ones keep their
        numbers; the one being collected must have been closed. The other map stays where it is when the graph is optimised,
        with `hold` this one. Returns what was added to its numbers."""
        if self._part_poses:
            raise ValueError("close the open keyframe first, its number would be given away")
        n, later = len(self.keyframes), 1 + max([self.session] + [k.session for k in self.keyframes])
        for k in other.keyframes:
            k.id, k.session = k.id + n, k.session + later
        self.keyframes += other.keyframes
        self.edges += [(i + n, j + n, *e) for i, j, *e in other.edges]
        self._fixed, self._reference_bev = self._fixed if hold else n + other._fixed, None
        if self._newest is not None:                     # the robot has just been recognised beside one of the new keyframes
            self._tie(self.keyframes[self._newest], other.keyframes)
        return n

    # ---- storage ------------------------------------------------------------------------------
    def copy(self) -> "MapBackend":
        """An independent one with the same content, for example to close its open keyframe before it is stored."""
        b = copy(self)
        b.keyframes, b.edges = [replace(k) for k in self.keyframes], list(self.edges)
        b._parts, b._part_poses = list(self._parts), list(self._part_poses)
        return b

    def save(self, path: str | Path) -> None:
        self.storage(path)()

    def storage(self, path: str | Path):
        """Copies what `optimize` may change and returns a function that writes it, for use in another thread."""
        path, ks = Path(path), list(self.keyframes)
        poses = [k.T_map_imu.copy() for k in ks]
        edges = [[i, j, np.asarray(T).ravel().tolist(), r, p, b] for i, j, T, r, p, b in self.edges]
        graph = json.dumps({"version": 1, "session": self.session, "fixed": self._fixed, "edges": edges})

        def write() -> None:
            path.mkdir(parents=True, exist_ok=True)
            tmp = path / "keyframes.tmp.npz"
            np.savez_compressed(tmp, t=[k.t for k in ks], T_odom_imu=[k.T_odom_imu for k in ks], T_map_imu=poses,
                                travel=[k.travel for k in ks], session=[k.session for k in ks],
                                count=[len(k.cloud) for k in ks], cloud=np.concatenate([k.cloud for k in ks]) if ks else np.zeros((0, 3), np.int16))
            tmp.replace(path / "keyframes.npz")
            tmp = path / "graph.tmp.json"
            tmp.write_text(graph)
            tmp.replace(path / "graph.json")
        return write

    @classmethod
    def load(cls, path: str | Path, config: BackendConfig | None = None) -> "MapBackend":
        """The stored keyframes. To go on from there, `join` them to the backend of the running session."""
        path = Path(path)
        b = cls(config)
        with np.load(path / "keyframes.npz", allow_pickle=False) as d:
            at = np.concatenate([[0], np.cumsum(d["count"])])
            cloud = d["cloud"]
            for i in range(len(d["t"])):
                b.keyframes.append(Keyframe(i, float(d["t"][i]), d["T_odom_imu"][i], d["T_map_imu"][i], cloud[at[i]:at[i + 1]],
                                            float(d["travel"][i]), int(d["session"][i])))
        g = json.loads((path / "graph.json").read_text())
        b.edges = [(i, j, np.array(T).reshape(4, 4), r, p, bool(w)) for i, j, T, r, p, w in g["edges"]]
        b._fixed = int(g.get("fixed", 0))
        return b

    def bytes(self) -> int:
        return sum(k.cloud.nbytes for k in self.keyframes)


def _level(T: np.ndarray) -> np.ndarray:
    """Rotation part of T without its yaw: maps body points to a gravity-aligned frame at the body origin."""
    yaw = yaw_of(T[:3, :3])
    c, s = np.cos(-yaw), np.sin(-yaw)
    out = np.eye(4)
    out[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ T[:3, :3]
    return out
