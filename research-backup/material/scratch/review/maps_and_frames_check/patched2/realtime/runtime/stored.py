"""Maps of earlier sessions, and the question whether the robot is in one of them.

The robot does not wait for the answer. It works in a map of its own, which starts empty, and the places it comes to are
looked up in the stored maps. Only when the answer is certain does `MapServer` move its own map into the frame of the
stored one and take over what that one knows. A robot that starts in a room it has never seen can therefore explore at
once, and it cannot spoil a stored map from a wrong place.

One place is enough when the scan fits and next to nothing contradicts it. With people around or changed doors the robot
has to come past several places, and the contradictions are added up on the way.
"""
from __future__ import annotations

import secrets
import shutil
import warnings
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.geometry import inv, rotation_angle
from realtime.mapping.backend import MapBackend
from realtime.mapping.consistency import Consistency, ConsistencyCheck
from realtime.mapping.global_grid import GlobalGrid
from realtime.semantic_memory.objects import ObjectMap

COLOR = ("xyz", "rgb", "info", "hits", "views", "owner")


@dataclass
class RecogniseConfig:
    at_once: float = 0.03            # share of contradicting structure up to which one place is enough, seen in two searches ...
    at_once_common: float = 5.0      # ... with so much structure in common [m]
    places: int = 3                  # otherwise so many places ...
    share: float = 0.10              # ... may contradict so much altogether
    spacing: float = 1.0             # between two places [m]
    agree_distance: float = 0.3      # two searches give the same answer [m]
    agree_angle: float = 0.05        # [rad]
    retry_distance: float = 1.0      # a search that has failed is repeated after so much travel [m] ...
    retry_time: float = 10.0         # ... or time [s]


def older(a: str, b: str) -> bool:
    """Which of two map frames is older. Names begin with the time of their creation; those of older versions do not."""
    return (a[:1] == "t", a) < (b[:1] == "t", b)


def map_writer(path: Path, color, backend: MapBackend, grid: GlobalGrid, things: ObjectMap, frame: str, others: list[Path] = ()):
    """Copies a map and returns a function that writes it to a directory, which may run in another thread. Files are replaced
    one by one; `stamp` tells whether they belong together. `others`: directories of maps in which the robot has not been
    recognised yet; those inside this directory were put aside by an earlier call and go when they have been joined."""
    write_graph, n = backend.storage(path), len(backend.keyframes)
    kept = [str(o.relative_to(path) if o.is_relative_to(path) else o.resolve()) for o in others]
    c = color.extract()
    parts = {"grid": grid.arrays() | {"others": np.array(kept, str), "frame": frame}, "things": things.arrays(), "color": {k: c[k] for k in COLOR}}

    def write() -> None:
        stamp = secrets.token_hex(8)
        write_graph()
        for name, arrays in parts.items():
            tmp = path / f"{name}.tmp.npz"
            np.savez_compressed(tmp, stamp=stamp, keyframes=n, **arrays)
            tmp.replace(path / f"{name}.npz")
        for d in path.glob("aside_*"):
            if d.resolve() not in {o.resolve() for o in others}:
                shutil.rmtree(d, ignore_errors=True)
    return write


class StoredMap:
    """`frame`: name of the map frame, which a map keeps through loop closures, and which a running map takes over with it."""

    def __init__(self, color, backend: MapBackend, grid: GlobalGrid, things: ObjectMap, frame: str, path: Path | None = None,
                 config: RecogniseConfig | None = None):
        self.color, self.backend, self.grid, self.things, self.frame, self.path = color, backend, grid, things, frame, path
        self.cfg = config or RecogniseConfig()
        self.copies: set[Path] = set()               # of a map of this run, which has no `path`
        self.searches = self.refused = 0
        self._check: ConsistencyCheck | None = None
        self.forget()

    def move(self, T: np.ndarray) -> None:
        c = self.backend.move(T)
        self.color.reanchor(c)
        self.things.reanchor(c)

    def forget(self) -> None:
        self.T: np.ndarray | None = None             # supposed pose of the running map in this one
        self.confirmed = False                       # a second search has given the same answer
        self.evidence: list[tuple[np.ndarray, Consistency]] = []
        self._failed: tuple[float, np.ndarray] | None = None

    @property
    def share(self) -> float:
        """Part of the structure that contradicts the supposed pose, over all places."""
        return sum(k.conflict for _, k in self.evidence) / max(0.5, sum(k.common for _, k in self.evidence))

    def look(self, now: float, cloud: np.ndarray, T_run_imu: np.ndarray) -> np.ndarray | None:
        """Compares the newest scans with the map. Returns the pose of the running map in this one as soon as it is certain."""
        c, p = self.cfg, T_run_imu[:3, 3].copy()
        if self._check is None:
            self._check = ConsistencyCheck(self.grid, self.color)
        if not self.confirmed:
            if self._failed is not None and np.linalg.norm(p - self._failed[1]) < c.retry_distance and now - self._failed[0] < c.retry_time:
                return None
            self.searches += 1
            r = self.backend.relocalize(cloud, T_run_imu, check=self._check)
            self.refused += r.refused
            if not r.ok:
                self.forget()
                self._failed = (now, p)
                return None
            T, last = r.T_map_imu @ inv(T_run_imu), self.T
            d = None if last is None else inv(last @ T_run_imu) @ r.T_map_imu
            self.confirmed = d is not None and np.linalg.norm(d[:3, 3]) < c.agree_distance and rotation_angle(d[:3, :3]) < c.agree_angle
            self.T, self.evidence = T, [(p, r.place)]
            sure = self.confirmed and r.place.common >= c.at_once_common and self.share <= c.at_once
            return T if sure else None
        if min(np.linalg.norm(p - q) for q, _ in self.evidence) < c.spacing:
            return None
        T0 = self.T @ T_run_imu
        r = self.backend.register(cloud, T0)
        d = inv(T0) @ r.T
        fits = r.converged and r.inlier_ratio >= self.backend.cfg.reloc_inlier and np.linalg.norm(d[:3, 3]) < 0.5 and rotation_angle(d[:3, :3]) < 0.1
        T = r.T if fits else T0
        k = self._check(T, cloud, self.backend.ground_at(T[:2, 3]))
        if fits or not k.ok:                         # otherwise this place is simply not in the stored map
            self.T = T @ inv(T_run_imu)
            self.evidence.append((p, k))
        if len(self.evidence) >= 2 and self.share > c.share:
            self.forget()
            self._failed = (now, p)
            return None
        return self.T if fits and len(self.evidence) >= c.places else None

    @classmethod
    def load(cls, path: str | Path, color_config, backend_config, seen: set | None = None) -> list["StoredMap"]:
        """The map in this directory, and those that had not been joined with it yet when it was written."""
        path, seen = Path(path), set() if seen is None else seen
        seen.add(path.resolve())
        b, color = MapBackend.load(path, backend_config), _core.ColorMap(color_config)
        with np.load(path / "grid.npz", allow_pickle=False) as g, np.load(path / "color.npz", allow_pickle=False) as c:
            stamp = str(g["stamp"])
            if stamp != str(c["stamp"]) or int(g["keyframes"]) != len(b.keyframes):
                raise ValueError(f"{path} is a mixture of two saved maps")
            grid = GlobalGrid.from_arrays(g, [k.T_map_imu for k in b.keyframes])
            color.load(*(np.ascontiguousarray(c[k]) for k in COLOR))
            others, frame = (g["others"].tolist(), str(g["frame"])) if "frame" in g.files else ([], stamp)
        things = ObjectMap()
        if (path / "things.npz").exists():           # maps of older versions have none
            with np.load(path / "things.npz", allow_pickle=False) as t:
                if str(t["stamp"]) == stamp:
                    things = ObjectMap.from_arrays(t)
        out = [cls(color, b, grid, things, frame, path)]
        for o in (path / o for o in others):         # an absolute path stays as it is
            if o.resolve() in seen:
                continue
            if (o / "grid.npz").exists():
                out += cls.load(o, color_config, backend_config, seen)
            else:
                warnings.warn(f"{path} belongs to the map {o}, which does not exist any more")
        return out
