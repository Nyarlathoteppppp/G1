"""Incremental spatial memory: one visual feature vector per 0.32 m voxel, placed with LiDAR geometry.

Selection follows the published LingBot-Navi builder: features are fused in 0.04 m voxels that keep one real
observation, and the model input takes the first fine voxel of every 0.32 m voxel. Because only that first
fine voxel ever reaches the model, it is the only one stored here. The result is identical to the
published two-stage procedure, with memory proportional to the coarse voxels. Features are kept as
bfloat16, the precision in which the vision transformer produces them.

Differences that a running robot needs: keyframe ownership, so that a loop closure moves the memory; a
bounded size; removal of voxels that were seen to be free; and stamps for age and change.
"""
from __future__ import annotations

import hashlib
import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from realtime.geometry import make, rot

FEATURE_DIM = 2560
_PREFERRED, _FALLBACK = 0, 1


@dataclass
class MemoryConfig:
    voxel: float = 0.32                 # spacing of the model input [m]
    fine_voxel: float = 0.04            # fusion voxel of the published builder [m], must divide `voxel`
    preferred_min_depth: float = 2.0    # observations in this range win over nearer and farther ones [m]
    preferred_max_depth: float = 5.0
    max_voxels: int = 20000             # 5.2 kB each
    evict_share: float = 0.05           # removed at once when full, least recently seen first
    refresh_after: float = np.inf       # a voxel not seen for this long takes the new observation [s]
    seed: int = 0


@dataclass
class UpdateStats:
    observations: int = 0
    added: int = 0
    replaced: int = 0
    refreshed: int = 0
    evicted: int = 0


@dataclass
class ModelInput:
    """Arrays the global model reads, plus the transform back to the map."""

    memory_xyz: np.ndarray              # (N, 3) float32, centred and turned about z
    memory_features: np.ndarray         # (N, D) float32
    block_cu_seqlens: np.ndarray        # int32 [0, N]
    T_map_memory: np.ndarray            # model frame ("first_block_meters") to map
    index: np.ndarray                   # row in the SpatialMemory arrays
    version: int
    t: float                            # newest observation

    @property
    def T_memory_map(self) -> np.ndarray:
        R, t = self.T_map_memory[:3, :3], self.T_map_memory[:3, 3]
        return make(R.T, -R.T @ t)


def to_bf16(x: np.ndarray) -> np.ndarray:
    """float32 -> bfloat16 bits, rounding to nearest even."""
    b = np.ascontiguousarray(x, np.float32).view(np.uint32)
    return ((b + 0x7FFF + ((b >> 16) & 1)) >> 16).astype(np.uint16)


def from_bf16(x: np.ndarray) -> np.ndarray:
    return (x.astype(np.uint32) << 16).view(np.float32)


def published_yaw(scene_key: str, block_id: str, seed: int = 42, degrees: float = 180.0) -> float:
    """Yaw that the published preparation applies to a block. Its loader refuses other settings."""
    h = hashlib.blake2b(f"{seed}\0{scene_key}\0{block_id}\0block_rotation_yaw".encode(), digest_size=8).digest()
    return float((2 * (int.from_bytes(h, "big") / 2 ** 64) - 1) * np.deg2rad(degrees))


class SpatialMemory:
    def __init__(self, config: MemoryConfig | None = None, feature_dim: int = FEATURE_DIM):
        self.cfg = config or MemoryConfig()
        self.ratio = int(round(self.cfg.voxel / self.cfg.fine_voxel))
        if self.ratio < 1 or abs(self.ratio * self.cfg.fine_voxel - self.cfg.voxel) > 1e-9:
            raise ValueError("fine_voxel must divide voxel")
        self.dim = feature_dim
        self.version = 0
        self.t = -np.inf
        self._rng = np.random.default_rng(self.cfg.seed)
        self._n = 0
        self._slots: dict[tuple[int, int, int], int] = {}
        self._allocate(256)

    # ---- storage ------------------------------------------------------------------------------
    def _fields(self) -> dict[str, tuple[tuple, type, float]]:
        # Two candidates per voxel: preferred depth range and fallback.
        return {"_feat": ((2, self.dim), np.uint16, 0), "_xyz": ((2, 3), np.float32, 0), "_depth": ((2,), np.float32, 0),
                "_prio": ((2,), np.float32, np.inf), "_owner": ((2,), np.int32, 0), "_has": ((2,), bool, False),
                "_fine": ((3,), np.int64, 0), "_count": ((), np.int32, 0), "_first": ((), np.float64, 0), "_last": ((), np.float64, 0)}

    def _allocate(self, capacity: int) -> None:
        for name, (shape, dtype, fill) in self._fields().items():
            new = np.full((capacity, *shape), fill, dtype)
            if self._n:
                new[:self._n] = getattr(self, name)[:self._n]
            setattr(self, name, new)

    def __len__(self) -> int:
        return self._n

    @property
    def nbytes(self) -> int:
        return sum(getattr(self, k).nbytes for k in self._fields())

    def _pick(self) -> tuple[np.ndarray, np.ndarray]:
        i = np.arange(self._n)
        return i, np.where(self._has[:self._n, _PREFERRED], _PREFERRED, _FALLBACK)

    @property
    def positions(self) -> np.ndarray:
        i, s = self._pick()
        return self._xyz[i, s]

    @property
    def features(self) -> np.ndarray:
        i, s = self._pick()
        return from_bf16(self._feat[i, s])

    @property
    def owners(self) -> np.ndarray:
        i, s = self._pick()
        return self._owner[i, s]

    @property
    def counts(self) -> np.ndarray:
        return self._count[:self._n].copy()

    @property
    def last_seen(self) -> np.ndarray:
        return self._last[:self._n].copy()

    # ---- input --------------------------------------------------------------------------------
    def update(self, t: float, positions: np.ndarray, features: np.ndarray, depths: np.ndarray, keyframe: int = 0,
               priority: np.ndarray | None = None) -> UpdateStats:
        """Adds the patches of one image. `positions` are in the map frame, `depths` along the optical axis.

        `priority` replaces the internal random numbers; the smallest value wins (reservoir sampling)."""
        c = self.cfg
        n = len(positions)
        st = UpdateStats(n)
        if not n:
            return st
        if features.shape != (n, self.dim) or len(depths) != n:
            raise ValueError("positions, features and depths differ in length or width")
        positions = np.asarray(positions, np.float32)
        ok = np.isfinite(positions).all(1) & np.isfinite(features).all(1)
        if not ok.all():
            raise ValueError("non-finite observation")
        priority = self._rng.random(n, np.float32) if priority is None else np.asarray(priority, np.float32)
        bits = to_bf16(features)
        fine = np.floor(positions / np.float32(c.fine_voxel)).astype(np.int64)
        stream = np.where((depths > c.preferred_min_depth) & (depths < c.preferred_max_depth), _PREFERRED, _FALLBACK)
        # Fine voxels in lexicographic order, as in the published builder: the first one claims the coarse voxel.
        for i in np.lexsort((np.arange(n), fine[:, 2], fine[:, 1], fine[:, 0])):
            f, s = fine[i], stream[i]
            key = tuple((f // self.ratio).tolist())
            k = self._slots.get(key)
            if k is None:
                if self._n >= c.max_voxels:
                    st.evicted += self._evict()
                k = self._n
                if k >= len(self._count):
                    self._allocate(min(c.max_voxels, 2 * k))
                self._reset(k, f, t)
                self._slots[key] = k
                self._n += 1
                st.added += 1
            elif t - self._last[k] > c.refresh_after:
                self._reset(k, f, t)
                st.refreshed += 1
            elif (self._fine[k] != f).any():
                self._last[k] = max(self._last[k], t)       # the voxel is still there, but another part of it represents it
                continue
            self._count[k] += 1
            self._last[k] = max(self._last[k], t)           # features may arrive out of order
            if not self._has[k, s] or priority[i] < self._prio[k, s]:
                st.replaced += int(self._has[k, s])
                self._has[k, s] = True
                self._feat[k, s], self._xyz[k, s], self._depth[k, s] = bits[i], positions[i], depths[i]
                self._prio[k, s], self._owner[k, s] = priority[i], keyframe
        self.version += 1
        self.t = max(self.t, t)
        return st

    def _reset(self, k: int, fine: np.ndarray, t: float) -> None:
        self._has[k], self._prio[k], self._count[k] = False, np.inf, 0
        self._fine[k], self._first[k], self._last[k] = fine, t, t

    def _evict(self) -> int:
        drop = max(1, int(self.cfg.evict_share * self._n))
        keep = np.ones(self._n, bool)
        keep[np.argsort(self._last[:self._n], kind="stable")[:drop]] = False
        return self._compact(keep)

    def _compact(self, keep: np.ndarray) -> int:
        rows = np.flatnonzero(keep)
        removed = self._n - len(rows)
        for name in self._fields():
            a = getattr(self, name)
            a[:len(rows)] = a[rows]
        self._n = len(rows)
        self._rekey()
        return removed

    def _rekey(self) -> None:
        self._slots = {tuple(k): i for i, k in enumerate((self._fine[:self._n] // self.ratio).tolist())}

    # ---- map changes --------------------------------------------------------------------------
    def remove(self, mask: np.ndarray) -> int:
        """Drops voxels, for example those the LiDAR has seen through since."""
        n = self._compact(~np.asarray(mask, bool)) if np.any(mask) else 0
        self.version += n > 0
        return n

    def unsupported(self, map_points: np.ndarray, radius: float = 0.25) -> np.ndarray:
        """Mask of voxels without any map point nearby, i.e. whose surface has been cleared from the map."""
        from scipy.spatial import cKDTree

        if not self._n:
            return np.zeros(0, bool)
        if not len(map_points):
            return np.ones(self._n, bool)
        d, _ = cKDTree(map_points).query(self.positions, distance_upper_bound=radius)
        return ~np.isfinite(d)

    def reanchor(self, corrections: list[np.ndarray]) -> int:
        """Moves every observation with its keyframe after a loop closure; corrections[k] = T_new inv(T_old),
        the list returned by MapBackend.optimize. Voxels that coincide afterwards are merged. Returns their number."""
        n = self._n
        if not n:
            return 0
        C = np.asarray(corrections, float)
        own = np.minimum(self._owner[:n], len(C) - 1)
        p = self._xyz[:n].astype(float)
        self._xyz[:n] = np.einsum("nsij,nsj->nsi", C[own, :3, :3], p) + C[own, :3, 3]
        i, s = self._pick()
        self._fine[:n] = np.floor(self._xyz[i, s] / np.float32(self.cfg.fine_voxel)).astype(np.int64)
        coarse = self._fine[:n] // self.ratio
        order = np.lexsort((-self._last[:n], -self._count[:n], coarse[:, 2], coarse[:, 1], coarse[:, 0]))
        c = coarse[order]
        lead = np.r_[True, (c[1:] != c[:-1]).any(1)]
        group = np.cumsum(lead) - 1
        winner = order[lead]
        count, last, first = np.zeros(len(winner), np.int64), np.full(len(winner), -np.inf), np.full(len(winner), np.inf)
        np.add.at(count, group, self._count[order])
        np.maximum.at(last, group, self._last[order])
        np.minimum.at(first, group, self._first[order])
        self._count[winner], self._last[winner], self._first[winner] = count, last, first
        keep = np.zeros(n, bool)
        keep[winner] = True
        self.version += 1
        merged = self._compact(keep)
        return merged

    # ---- output -------------------------------------------------------------------------------
    def model_input(self, scene_key: str = "scene", block_id: str = "block_00", min_count: int = 1) -> ModelInput:
        """Single-block model input. One block in one frame needs no predicted pose between blocks."""
        i, s = self._pick()
        m = self._count[:self._n] >= min_count
        i, s = i[m], s[m]
        if not len(i):
            raise ValueError("the memory is empty; explore first")
        xyz = self._xyz[i, s].astype(np.float64)
        center = self._xyz[i, s].mean(axis=0, dtype=np.float64)
        R = rot("z", published_yaw(scene_key, block_id))
        q = ((xyz - center) @ R.T).astype(np.float32)
        order = np.lexsort((q[:, 2], q[:, 1], q[:, 0]))
        i, s = i[order], s[order]
        return ModelInput(q[order], from_bf16(self._feat[i, s]), np.array([0, len(i)], np.int32), make(R.T, center), i, self.version, self.t)

    def write_model_input(self, path: str | Path, scene_key: str = "scene", block_id: str = "block_00") -> ModelInput:
        """Writes the `memory.npz` that LingBotNavi.predict reads."""
        m = self.model_input(scene_key, block_id)
        meta = dict(format="lingbot-navi-memory-v1", scene_key=scene_key, block_ids=[block_id], feature_dim=self.dim,
                    coordinate_frame="independent_block_local_meters",
                    preparation=dict(voxel_size=self.cfg.voxel, rotation_degrees=[0.0, 0.0, 180.0], seed=42))
        _write_npz(path, memory_xyz=m.memory_xyz, memory_features=m.memory_features, block_cu_seqlens=m.block_cu_seqlens,
                   metadata_json=np.asarray(json.dumps(meta)))
        return m

    def write_block(self, path: str | Path) -> None:
        """Writes the raw block (`xyz`, `features`, map frame) that the published `prepare_memory` reads."""
        _write_npz(path, xyz=self.positions, features=self.features)

    # ---- persistence --------------------------------------------------------------------------
    def save(self, path: str | Path, map_id: str = "") -> None:
        """Stores everything for a later mission. `map_id` ties the memory to the keyframe map it refers to."""
        arrays = {k[1:]: getattr(self, k)[:self._n] for k in self._fields()}
        meta = dict(format="g1rt-spatial-memory-v1", dim=self.dim, map_id=map_id, version=self.version, t=float(self.t),
                    config={k: (v if np.isfinite(v) else None) for k, v in asdict(self.cfg).items()})
        _write_npz(path, metadata_json=np.asarray(json.dumps(meta)), **arrays)

    @classmethod
    def load(cls, path: str | Path, map_id: str | None = None) -> "SpatialMemory":
        with np.load(path, allow_pickle=False) as d:
            meta = json.loads(d["metadata_json"].item())
            if meta.get("format") != "g1rt-spatial-memory-v1":
                raise ValueError(f"{path}: not a spatial memory")
            if map_id is not None and meta["map_id"] != map_id:
                raise ValueError(f"{path}: belongs to map {meta['map_id']!r}, not {map_id!r}")
            out = cls(MemoryConfig(**{k: (np.inf if v is None else v) for k, v in meta["config"].items()}), meta["dim"])
            n = len(d["count"])
            out._allocate(max(256, n))
            for k in out._fields():
                getattr(out, k)[:n] = d[k[1:]]
            out._n, out.version, out.t = n, meta["version"], meta["t"]
        out._rekey()
        return out


def _write_npz(path: str | Path, **arrays) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    with open(tmp, "wb") as f:
        np.savez(f, **arrays)
    os.replace(tmp, path)
