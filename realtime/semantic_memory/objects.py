"""Map of the things the robot has seen, searchable by words.

Every detection of `vision/open_vocabulary.py` gets a position from the LiDAR points inside its box. Detections of the
same thing from different places are merged: near each other in the map and similar in appearance. An entry costs about
2 KB, a question takes less than a millisecond, and no image is needed any more. Entries belong to keyframes and move
with them after a loop closure. They are stored with the map, so the next task starts with this knowledge.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from realtime.geometry import transform
from realtime.vision.open_vocabulary import EMBED, Detections, text_score

from .coverage import Looked
from .depth import PatchDepth, Place, Sight


@dataclass
class ObjectConfig:
    merge_distance: float = 0.6      # [m], plus a share of the size and of the viewing distance
    merge_similarity: float = 0.80   # cosine between the vectors of two views of the same thing
    max_size: float = 6.0            # larger things are walls, floors or whole rooms [m]
    max_distance: float = 10.0       # detections further away are not located well enough [m]
    max_objects: int = 5000          # the one that has not been seen for the longest time goes first
    front_share: float = 0.4         # the nearest surface with this share of the points in a box is the object
    front_gap: float = 0.5           # and this much free space separates it from what is behind [m]
    min_points: int = 3              # a box with fewer LiDAR points has no place
    projection_error: float = 0.03   # of a point in the picture, across the ray [m]
    missing_after: int = 3           # so many pictures with a free line through a thing ...
    missing_share: float = 0.33      # ... and this many per picture that has shown it: it is probably not there any more
    missing_range: float = 0.8       # part of the distance from which it has been seen; further away nobody expects to see it


@dataclass
class Located:
    center: np.ndarray               # (3,)
    size: float                      # diameter of the points [m]
    distance: float                  # from the camera [m]
    eye: np.ndarray | None = None    # (3,) where the camera was


@dataclass
class Match:
    index: int                       # `ObjectMap.id` of the thing, stable until it is removed
    position: np.ndarray             # (3,) map frame
    size: float
    score: float
    views: int
    last_seen: float


def locate(d: PatchDepth, box: np.ndarray, cfg: ObjectConfig = ObjectConfig()) -> Located | None:
    """Position of what a box shows, from the LiDAR points that project into it. Behind the thing there is background, and beside
    a small box often something near: the edge of the door through which the thing is seen."""
    lo, hi, px = np.asarray(box[:2], float), np.asarray(box[2:], float), d.pixels
    edge = 0.1 * (hi - lo)
    for error in (cfg.projection_error, 0.0):            # near points have to be further inside than far ones
        m = edge + (error * d.focal / px[:, 2])[:, None]
        k = np.flatnonzero(((px[:, :2] >= lo + m) & (px[:, :2] <= hi - m)).all(1))
        if len(k) >= cfg.min_points:
            break
    else:
        return None
    k = k[np.argsort(px[k, 2])]
    z = px[k, 2]
    group = np.concatenate([[0], np.cumsum(np.diff(z) > np.maximum(cfg.front_gap, 0.1 * z[:-1]))])
    share = np.bincount(group) / len(k)
    g = next((g for g, s in enumerate(share) if s >= cfg.front_share), int(share.argmax()))
    z, p = z[group == g], d.seen[k[group == g]]
    center = np.median(p, axis=0)
    return Located(center, 2 * float(np.percentile(np.linalg.norm(p - center, axis=1), 80)), float(np.median(z)))


class ObjectMap:
    """Parallel arrays, one row per thing. `looked`: the surfaces on which nothing else has been seen."""

    FIELDS = {"id": ((), np.int64), "position": ((3,), np.float64), "size": ((), np.float32), "vector": ((EMBED,), np.float32), "shift": ((), np.float32),
              "scale": ((), np.float32), "objectness": ((), np.float32), "weight": ((), np.float32), "views": ((), np.int32), "misses": ((), np.int32), "far": ((), np.float32), "owner": ((), np.int32),
              "first_seen": ((), np.float64), "last_seen": ((), np.float64),
              "side": ((2,), np.float32)}        # mean horizontal direction to the cameras; short when it has been seen from all around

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
            side = np.zeros(2) if p.eye is None else p.eye[:2] - p.center[:2]
            side = side / max(1e-6, float(np.linalg.norm(side)))
            k = self._same(p, v, taken)
            if k is None:
                k = self._new()
                self.position[k], self.size[k], self.vector[k], self.shift[k], self.scale[k] = p.center, p.size, v, found.shift[i], found.scale[i]
                self.weight[k], self.first_seen[k], self.side[k] = w, t, side
            else:
                a = w / (self.weight[k] + w)
                self.position[k] += a * (p.center - self.position[k])
                self.size[k] += a * (p.size - self.size[k])
                self.vector[k] += a * (v - self.vector[k])
                self.shift[k] += a * (found.shift[i] - self.shift[k])
                self.scale[k] += a * (found.scale[i] - self.scale[k])
                self.side[k] += a * (side - self.side[k]) if side.any() else 0.0
                self.weight[k] = min(self.weight[k] + w, 10.0)       # keeps following slow changes
            self.views[k] += 1
            self.far[k] = max(self.far[k], p.distance)
            self.objectness[k], self.owner[k], self.last_seen[k] = max(self.objectness[k], found.objectness[i]), keyframe, t
            taken.add(int(k))
            out[i] = self.id[k]
        if len(self) > c.max_objects:
            self._keep(np.sort(np.argsort(-self.last_seen, kind="stable")[:c.max_objects]))
        return out

    def note_missing(self, seen: np.ndarray, picture: Sight, found: Detections) -> None:
        """Counts the pictures in which a thing should be and is not: rays pass through its place, and the detector does not
        report it. It has been carried away, or it was put at a wrong place from afar. It stays in the map, because a thin
        thing can hide between two rays. `seen`: the answer of `add` for `found`."""
        known = np.isin(self.id, seen[seen > 0])
        self.misses[known] = 0
        distance = np.linalg.norm(self.position - picture.T_map_view[:3, 3], axis=1)
        k = np.flatnonzero(~known & (distance < self.cfg.missing_range * self.far))
        k = k[picture.at(self.position[k], self.size[k], 0.8) == Place.EMPTY]
        # A thin or dark thing is recognised but gets no distance, or that of the wall behind it.
        alike = self.vector[k] @ found.vectors.T >= self.cfg.merge_similarity * np.maximum(np.linalg.norm(self.vector[k], axis=1), 1e-6)[:, None]
        self.misses[k[~(alike & picture.inside(self.position[k], found.boxes)).any(1)]] += 1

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
        self.side = np.einsum("nij,nj->ni", T[:, :2, :2], self.side).astype(np.float32)

    def join(self, other: "ObjectMap", shift: int) -> None:
        """Takes over the things of an older map in the same frame, whose keyframe numbers have grown by `shift`. Clocks of
        different sessions cannot be compared, so the time of these things is 0."""
        new, taken = {}, set()                               # two things of one map are not the same
        for i in range(len(other)):
            k = self._same(Located(other.position[i], float(other.size[i]), 1.0), other.vector[i], taken)
            if k is None:
                k = self._new()
                for f in self.FIELDS:
                    if f not in ("id", "first_seen", "last_seen"):
                        getattr(self, f)[k] = getattr(other, f)[i]
                self.owner[k] += shift
            else:
                self.views[k], self.far[k], self.first_seen[k] = self.views[k] + other.views[i], max(self.far[k], other.far[i]), 0.0
            taken.add(int(k))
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
            v = np.asarray(a[k], kind) if k != "side" or k in a else np.zeros((len(a["id"]), *shape), kind)      # new in this version
            if v.shape[1:] != shape or len(v) != len(a["id"]):
                raise ValueError(f"object map: bad field {k} {v.shape}")
            setattr(m, k, v.copy())
        m._next = int(m.id.max(initial=0)) + 1
        m.refused = {(int(i), str(q)) for i, q in zip(a["refused_id"], a["refused_phrase"])}
        m.looked = Looked.from_arrays(a)
        return m


def places_in_map(found: Detections, d: PatchDepth, T_map_ref: np.ndarray | None = None, cfg: ObjectConfig = ObjectConfig(),
                  eye: np.ndarray | None = None) -> list[Located | None]:
    """Locates all detections of one image; `T_map_ref` moves them from the frame of the points to the map. `eye`: where the
    camera was, in the map."""
    order = np.argsort(d.pixels[:, 0])               # so that every box only has to look at the points of its own columns
    px, seen = d.pixels[order], d.seen[order]
    ends = np.searchsorted(px[:, 0], np.reshape(found.boxes, (-1, 4))[:, ::2])
    out = [locate(replace(d, pixels=px[i:j], seen=seen[i:j]), b, cfg) for b, (i, j) in zip(found.boxes, ends)]
    for p in out:
        if p is not None:
            p.center, p.eye = p.center if T_map_ref is None else transform(T_map_ref, p.center[None])[0], eye
    return out
