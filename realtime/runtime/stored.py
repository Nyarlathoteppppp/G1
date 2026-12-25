"""Maps of earlier sessions, and the question whether the robot is in one of them.

The robot does not wait for the answer. It works in a map of its own, which starts empty, and the places it comes to are
looked up in the stored maps. When one is recognised, `MapServer` makes one map of both. A robot that starts in a room it
has never seen can therefore explore at once.

One place is enough when the scan fits and next to nothing contradicts it. With people around or changed doors the robot
has to come past several places, and the contradictions are added up on the way. Only what the LiDAR sees counts: two rooms
that are built and furnished alike cannot be told apart, and a map joined in the wrong one of them is spoiled.
"""
from __future__ import annotations

import secrets
import shutil
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.geometry import inv, rotation_angle, transform
from realtime.mapping.backend import MapBackend
from realtime.mapping.consistency import Consistency, ConsistencyCheck
from realtime.mapping.global_grid import GlobalGrid
from realtime.mapping.no_go import NoGo
from realtime.semantic_memory.objects import ObjectMap

from .map_files import is_name, new_name, read_index, sync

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


class StoredMap:
    """A map in which the robot has not been recognised yet. It does not change any more.

    `frame`: name of the map frame, which a map keeps through loop closures. `name`: of its subdirectory, see `map_files.py`.
    `library`: directory in which it is kept for good, None for a map of this run."""

    def __init__(self, color, backend: MapBackend, grid: GlobalGrid, things: ObjectMap, no_go: NoGo, frame: str, name: str | None = None,
                 library: Path | None = None, config: RecogniseConfig | None = None):
        self.color, self.backend, self.grid, self.things, self.no_go, self.frame, self.library = color, backend, grid, things, no_go, frame, library
        self.name = name or new_name(frame)
        self.cfg = config or RecogniseConfig()
        self.searches = self.refused = 0
        self._check: ConsistencyCheck | None = None
        self.forget()

    def forget(self) -> None:
        self.T: np.ndarray | None = None             # supposed pose of the odometry frame, which no loop closure bends, in this one
        self.confirmed = False                       # a second search has given the same answer
        self.evidence: list[tuple[np.ndarray, Consistency]] = []
        self._failed: tuple[float, np.ndarray] | None = None

    @property
    def share(self) -> float:
        """Part of the structure that contradicts the supposed pose, over all places."""
        return sum(k.conflict for _, k in self.evidence) / max(0.5, sum(k.common for _, k in self.evidence))

    def look(self, now: float, cloud: np.ndarray, T_odom_imu: np.ndarray) -> np.ndarray | None:
        """Compares the newest scans with the map. Returns the pose of the odometry frame in this one as soon as it is certain."""
        c, p = self.cfg, T_odom_imu[:3, 3].copy()
        if self._check is None:
            self._check = ConsistencyCheck(self.grid, self.color)
        if not self.confirmed:
            if self._failed is not None and np.linalg.norm(p - self._failed[1]) < c.retry_distance and now - self._failed[0] < c.retry_time:
                return None
            self.searches += 1
            r = self.backend.relocalize(cloud, T_odom_imu, check=self._check)
            self.refused += r.refused
            if not r.ok:
                self.forget()
                self._failed = (now, p)
                return None
            T, last = r.T_map_imu @ inv(T_odom_imu), self.T
            d = None if last is None else inv(last @ T_odom_imu) @ r.T_map_imu
            self.confirmed = d is not None and np.linalg.norm(d[:3, 3]) < c.agree_distance and rotation_angle(d[:3, :3]) < c.agree_angle
            self.T, self.evidence = T, [(p, r.place)]
            sure = self.confirmed and r.place.common >= c.at_once_common and self.share <= c.at_once
            return T if sure else None
        if min(np.linalg.norm(p - q) for q, _ in self.evidence) < c.spacing:
            return None
        T0 = self.T @ T_odom_imu
        r = self.backend.register(cloud, T0)
        d = inv(T0) @ r.T
        fits = r.converged and r.inlier_ratio >= self.backend.cfg.reloc_inlier and np.linalg.norm(d[:3, 3]) < 0.5 and rotation_angle(d[:3, :3]) < 0.1
        T = r.T if fits else T0
        k = self._check(T, cloud, self.backend.ground_at(T[:2, 3]))
        if fits or not k.ok:                         # otherwise this place is simply not in the stored map
            self.T = T @ inv(T_odom_imu)
            self.evidence.append((p, k))
        if len(self.evidence) >= 2 and self.share > c.share:
            self.forget()
            self._failed = (now, p)
            return None
        return self.T if fits and len(self.evidence) >= c.places else None

    def hand_over(self, T: np.ndarray) -> dict:
        """Moves the map by T and returns its voxels, for the running map to take in. What belongs to a keyframe that was still
        open goes to the last one; its number would be that of the next keyframe of the robot."""
        last = len(self.backend.keyframes) - 1
        moved = self.backend.move(T)
        self.things.reanchor(moved)
        self.no_go.reanchor(moved)
        for o in (self.things, self.things.looked):
            o.owner = np.minimum(o.owner, last)
        c = self.color.extract()
        return {**c, "xyz": transform(T, c["xyz"]).astype(np.float32), "owner": np.minimum(c["owner"], last)}

    # ---- storage ------------------------------------------------------------------------------
    def writer(self, path: Path):
        """Copies the map and returns a function that writes it into the directory of maps `path`; it may run in another thread."""
        d, c = path / self.name, self.color.extract()
        write_graph = self.backend.storage(d)
        parts = {"grid": self.grid.arrays() | {"frame": self.frame}, "things": self.things.arrays(), "no_go": self.no_go.arrays(), "color": {k: c[k] for k in COLOR}}

        def write() -> None:
            shutil.rmtree(d, ignore_errors=True)         # left by a process that was killed
            d.mkdir(parents=True)
            write_graph()
            for name, arrays in parts.items():
                np.savez_compressed(d / f"{name}.npz", **arrays)
            for f in (*d.iterdir(), d):
                sync(f)
        return write

    @classmethod
    def load(cls, d: Path, color_config, backend_config, library: Path | None = None) -> "StoredMap":
        b, color, things, no_go = MapBackend.load(d, backend_config), _core.ColorMap(color_config), ObjectMap(), NoGo()
        with np.load(d / "grid.npz", allow_pickle=False) as g, np.load(d / "color.npz", allow_pickle=False) as c:
            grid = GlobalGrid.from_arrays(g, [k.T_map_imu for k in b.keyframes])
            color.load(*(np.ascontiguousarray(c[k]) for k in COLOR))
            frame = str(g["frame"]) if "frame" in g.files else secrets.token_hex(8)
        if (d / "things.npz").exists():                  # maps of older versions have none
            with np.load(d / "things.npz", allow_pickle=False) as t:
                things = ObjectMap.from_arrays(t)
        if (d / "no_go.npz").exists():
            with np.load(d / "no_go.npz", allow_pickle=False) as t:
                no_go = NoGo.from_arrays(t)
        return cls(color, b, grid, things, no_go, frame, d.name if is_name(d.name) else None, library)


def load_maps(path: str | Path, color_config, backend_config, own: bool = False) -> tuple[str, list[StoredMap]]:
    """The name of the frame that coordinates refer to, and the maps in a directory. `own`: this run has stored them, before one
    of its processes has died."""
    path = Path(path).resolve()
    index, out = read_index(path), []
    if not index["maps"]:
        raise ValueError(f"{path} holds no map")
    for m in index["maps"]:
        library = Path(m["library"]) if m["library"] else None if own else path
        s = StoredMap.load(path / m["name"], color_config, backend_config, library)
        if s.backend.keyframes:                          # or there is no place to be recognised at
            out.append(s)
    frames = [s.frame for s in out]
    return index["home"] if index["home"] in frames else frames[0] if frames else "", out
