"""Map of the things the robot has seen, searchable by words.

Every detection of `vision/open_vocabulary.py` gets a position from the LiDAR points inside its box. Detections of the
same thing from different places are merged: near each other in the map and similar in appearance. An entry costs about
2 KB, a question takes less than a millisecond, and no image is needed any more. Entries belong to keyframes and move
with them after a loop closure. They are stored with the map, so the next task starts with this knowledge.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from realtime.geometry import inv, transform
from realtime.vision.open_vocabulary import EMBED, Detections, text_score

from .coverage import Looked
from .depth import PatchDepth


@dataclass
class ObjectConfig:
    merge_distance: float = 0.6      # [m], plus a share of the size and of the viewing distance
    merge_similarity: float = 0.80   # cosine between the vectors of two views of the same thing
    max_size: float = 6.0            # larger things are walls, floors or whole rooms [m]
    max_distance: float = 10.0       # detections further away are not located well enough [m]
    max_objects: int = 5000          # the one that has not been seen for the longest time goes first
    front_share: float = 0.25        # the nearest surface that fills this share of a box is the object
    front_gap: float = 0.5           # and this much free space separates it from what is behind [m]
    missing_after: int = 3           # so many pictures with a free line through a thing ...
    missing_share: float = 0.33      # ... and this many per picture that has shown it: it is probably not there any more
    missing_range: float = 0.8       # part of the distance from which it has been seen; further away nobody expects to see it


@dataclass
class Located:
    center: np.ndarray               # (3,)
    size: float                      # diameter of the points [m]
    distance: float                  # from the camera [m]


@dataclass
class Match:
    index: int                       # `ObjectMap.id` of the thing, stable until it is removed
    position: np.ndarray             # (3,) map frame
    size: float
    score: float
    views: int
    last_seen: float


def locate(d: PatchDepth, box: np.ndarray, patch: int, cfg: ObjectConfig = ObjectConfig()) -> Located | None:
    """Position of what a box shows. The box also contains background, which is further away than the thing itself."""
    x0, y0, x1, y1 = box
    mx, my = 0.1 * (x1 - x0), 0.1 * (y1 - y0)
    rows, cols = d.depth.shape
    u, v = (np.arange(cols) + 0.5) * patch, (np.arange(rows) + 0.5) * patch
    inside = ((v >= y0 + my) & (v <= y1 - my))[:, None] & ((u >= x0 + mx) & (u <= x1 - mx))[None, :]
    if not inside.any():             # smaller than a patch
        i, j = int(np.clip((y0 + y1) / 2 / patch, 0, rows - 1)), int(np.clip((x0 + x1) / 2 / patch, 0, cols - 1))
        inside[i, j] = True
    use = inside & d.valid
    if not use.any():
        return None
    z, p = d.depth[use], d.points[use]
    order = np.argsort(z)
    z, p = z[order], p[order]
    cuts = np.flatnonzero(np.diff(z) > np.maximum(cfg.front_gap, 0.1 * z[:-1])) + 1
    groups = np.split(np.arange(len(z)), cuts)
    g = next((g for g in groups if len(g) >= cfg.front_share * len(z)), max(groups, key=len))
    center = np.median(p[g], axis=0)
    size = 2 * float(np.percentile(np.linalg.norm(p[g] - center, axis=1), 80))
    return Located(center, size, float(np.median(z[g])))


class ObjectMap:
    """Parallel arrays, one row per thing. `looked`: the surfaces on which nothing else has been seen."""

    FIELDS = {"id": ((), np.int64), "position": ((3,), np.float64), "size": ((), np.float32), "vector": ((EMBED,), np.float32), "shift": ((), np.float32),
              "scale": ((), np.float32), "objectness": ((), np.float32), "weight": ((), np.float32), "views": ((), np.int32), "misses": ((), np.int32), "far": ((), np.float32), "owner": ((), np.int32),
              "first_seen": ((), np.float64), "last_seen": ((), np.float64)}

    def __init__(self, config: ObjectConfig | None = None):
        self.cfg = config or ObjectConfig()
        for k, (shape, kind) in self.FIELDS.items():
            setattr(self, k, np.zeros((0, *shape), kind))
        self._next = 1
        self.refused: set[tuple[int, str]] = set()           # (id, phrase): looked at from close by, and it is not that
        self.looked = Looked()

    def __len__(self) -> int:
        return len(self.id)

    @property
    def nbytes(self) -> int:
        return sum(getattr(self, k).nbytes for k in self.FIELDS)

    def add(self, t: float, found: Detections, places: list[Located | None], keyframe: int) -> np.ndarray:
        """`places` in the map frame. Returns the id of the thing every detection was assigned to, 0 for none."""
        c, out, taken = self.cfg, np.zeros(len(found), np.int64), set()
        for i in np.argsort(-found.objectness):
            p = places[i]
            if p is None or p.size > c.max_size or p.distance > c.max_distance:
                continue
            w, v = 1.0 / max(1.0, p.distance), found.vectors[i]
            k = self._same(p, v, taken)
            if k is None:
                k = self._new()
                self.position[k], self.size[k], self.vector[k], self.shift[k], self.scale[k] = p.center, p.size, v, found.shift[i], found.scale[i]
                self.weight[k], self.first_seen[k] = w, t
            else:
                a = w / (self.weight[k] + w)
                self.position[k] += a * (p.center - self.position[k])
                self.size[k] += a * (p.size - self.size[k])
                self.vector[k] += a * (v - self.vector[k])
                self.shift[k] += a * (found.shift[i] - self.shift[k])
                self.scale[k] += a * (found.scale[i] - self.scale[k])
                self.weight[k] = min(self.weight[k] + w, 10.0)       # keeps following slow changes
            self.views[k] += 1
            self.far[k] = max(self.far[k], p.distance)
            self.objectness[k], self.owner[k], self.last_seen[k] = max(self.objectness[k], found.objectness[i]), keyframe, t
            taken.add(int(k))
            out[i] = self.id[k]
        if len(self) > c.max_objects:
            self._keep(np.sort(np.argsort(-self.last_seen, kind="stable")[:c.max_objects]))
        return out

    def note_missing(self, seen: np.ndarray, d: PatchDepth, patch: int, K: np.ndarray, T_map_view: np.ndarray) -> None:
        """Counts the pictures in which a thing should be and is not: rays pass through its place, and the detector does not
        report it. It has been carried away, or it was put at a wrong place from afar. It stays in the map, because a thin
        thing can hide between two rays. `seen`: the answer of `add`. `T_map_view`: optical axes, z forward."""
        rows, cols = d.depth.shape
        q = transform(inv(T_map_view), self.position)
        z = np.maximum(q[:, 2], 1e-3)
        i, j = np.floor((K[1, 1] * q[:, 1] / z + K[1, 2] + 0.5) / patch), np.floor((K[0, 0] * q[:, 0] / z + K[0, 2] + 0.5) / patch)
        ok = (q[:, 2] > 0.8) & (z < self.cfg.missing_range * self.far) & (i >= 1) & (j >= 1) & (i < rows - 1) & (j < cols - 1)
        known = np.isin(self.id, seen[seen > 0])
        self.misses[known] = 0
        for k in np.flatnonzero(ok & ~known):
            a, b = int(i[k]), int(j[k])
            around = d.depth[a - 1:a + 2, b - 1:b + 2]
            around = around[np.isfinite(around)]
            if len(around) >= 5 and around.min() > z[k] + 0.5 * self.size[k] + max(0.4, 0.1 * z[k]):
                self.misses[k] += 1

    @property
    def missing(self) -> np.ndarray:
        return (self.misses >= self.cfg.missing_after) & (self.misses >= self.cfg.missing_share * self.views)

    def _same(self, p: Located, v: np.ndarray, taken: set) -> int | None:
        if not len(self):
            return None
        reach = self.cfg.merge_distance + 0.3 * np.minimum(self.size, p.size) + 0.03 * p.distance
        near = np.flatnonzero(np.linalg.norm(self.position - p.center, axis=1) < reach)
        near = np.array([k for k in near if int(k) not in taken], int)       # one image shows every thing once
        if not len(near):
            return None
        s = self.vector[near] @ v / np.maximum(np.linalg.norm(self.vector[near], axis=1), 1e-6)
        return int(near[s.argmax()]) if s.max() >= self.cfg.merge_similarity else None

    def _new(self) -> int:
        for k, (shape, kind) in self.FIELDS.items():
            setattr(self, k, np.concatenate([getattr(self, k), np.zeros((1, *shape), kind)]))
        self.id[-1], self._next = self._next, self._next + 1
        return len(self) - 1

    def _keep(self, index: np.ndarray) -> None:
        for k in self.FIELDS:
            setattr(self, k, getattr(self, k)[index])
        left = set(self.id.tolist())
        self.refused = {(i, q) for i, q in self.refused if i in left}

    def scores(self, text: np.ndarray) -> np.ndarray:
        """(N,) probability that a thing fits the unit text vector (D,)."""
        n = np.maximum(np.linalg.norm(self.vector, axis=1, keepdims=True), 1e-6)
        return text_score(self.vector / n, self.shift, self.scale, text)[:, 0]

    def query(self, text: np.ndarray, min_score: float = 0.0, min_views: int = 1, limit: int = 5, without=(), missing: bool = True) -> list[Match]:
        """Best fitting things, best first. `without`: ids that have been ruled out. `missing`: also those that are probably gone."""
        if not len(self):
            return []
        s = self.scores(text)
        ok = (s >= min_score) & (self.views >= min_views) & ~np.isin(self.id, list(without)) & (missing | ~self.missing)
        k = np.flatnonzero(ok)
        return [Match(int(self.id[i]), self.position[i].copy(), float(self.size[i]), float(s[i]), int(self.views[i]), float(self.last_seen[i]))
                for i in k[np.argsort(-s[k], kind="stable")][:limit]]

    def get(self, id_: int) -> int | None:
        k = np.flatnonzero(self.id == id_)
        return int(k[0]) if len(k) else None

    def remove(self, ids) -> None:
        self._keep(np.flatnonzero(~np.isin(self.id, list(ids))))

    def reanchor(self, corrections: list[np.ndarray]) -> None:
        """Moves every thing with the keyframe from which it was seen last."""
        C = np.asarray(corrections, float)
        self.looked.reanchor(C)
        if not len(self) or not len(C):
            return
        T = C[np.clip(self.owner, 0, len(C) - 1)]
        self.position = np.einsum("nij,nj->ni", T[:, :3, :3], self.position) + T[:, :3, 3]

    def join(self, other: "ObjectMap", shift: int) -> None:
        """Takes over the things of an older map in the same frame, whose keyframe numbers have grown by `shift`. Clocks of
        different sessions cannot be compared, so the time of these things is 0."""
        new = {}
        for i in range(len(other)):
            k = self._same(Located(other.position[i], float(other.size[i]), 1.0), other.vector[i], set())
            if k is None:
                k = self._new()
                for f in self.FIELDS:
                    if f not in ("id", "first_seen", "last_seen"):
                        getattr(self, f)[k] = getattr(other, f)[i]
                self.owner[k] += shift
            else:
                self.views[k], self.far[k], self.first_seen[k] = self.views[k] + other.views[i], max(self.far[k], other.far[i]), 0.0
            new[int(other.id[i])] = int(self.id[k])
        self.refused |= {(new[i], q) for i, q in other.refused if i in new}
        self.looked.join(other.looked, shift)

    def arrays(self) -> dict[str, np.ndarray]:
        r = sorted(self.refused)
        return {k: getattr(self, k).copy() for k in self.FIELDS} | self.looked.arrays() | {
            "refused_id": np.array([i for i, _ in r], np.int64), "refused_phrase": np.array([q for _, q in r], str)}

    def save(self, path: str | Path) -> None:
        np.savez_compressed(path, **self.arrays())

    @classmethod
    def from_arrays(cls, a, config: ObjectConfig | None = None) -> "ObjectMap":
        m = cls(config)
        for k, (shape, kind) in cls.FIELDS.items():
            v = np.asarray(a[k], kind)
            if v.shape[1:] != shape or len(v) != len(a["id"]):
                raise ValueError(f"object map: bad field {k} {v.shape}")
            setattr(m, k, v.copy())
        m._next = int(m.id.max(initial=0)) + 1
        m.refused = {(int(i), str(q)) for i, q in zip(a["refused_id"], a["refused_phrase"])}
        m.looked = Looked.from_arrays(a)
        return m


def places_in_map(found: Detections, d: PatchDepth, patch: int, T_map_ref: np.ndarray | None = None, cfg: ObjectConfig = ObjectConfig()) -> list[Located | None]:
    """Locates all detections of one image; `T_map_ref` moves them from the frame of the points to the map."""
    out = [locate(d, b, patch, cfg) for b in found.boxes]
    if T_map_ref is not None:
        for p in out:
            if p is not None:
                p.center = transform(T_map_ref, p.center[None])[0]
    return out
