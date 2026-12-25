"""Maps of earlier sessions, and the question whether the robot is in one of them.

The robot does not wait for the answer. It works in a map of its own, which starts empty, and the places it comes to are
looked up in the stored maps. Only when the answer is certain does `MapServer` move its own map into the frame of the
stored one and take over what that one knows. A robot that starts in a room it has never seen can therefore explore at
once, and it cannot spoil a stored map from a wrong place.

One place is enough when the scan fits and next to nothing contradicts it. With people around or changed doors the robot
has to come past several places, and the contradictions are added up on the way.
"""
from __future__ import annotations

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


class StoredMap:
    def __init__(self, color, backend: MapBackend, grid: GlobalGrid, things: ObjectMap, path: Path | None = None, config: RecogniseConfig | None = None):
        self.color, self.backend, self.grid, self.things, self.path = color, backend, grid, things, path
        self.cfg = config or RecogniseConfig()
        self.searches = self.refused = 0
        self._check: ConsistencyCheck | None = None
        self.forget()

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
    def load(cls, path: str | Path, color_config, backend_config) -> list["StoredMap"]:
        """The map in this directory, and those that had not been joined with it yet when it was written."""
        path = Path(path)
        b, color = MapBackend.load(path, backend_config), _core.ColorMap(color_config)
        with np.load(path / "grid.npz", allow_pickle=False) as g, np.load(path / "color.npz", allow_pickle=False) as c:
            stamp = str(g["stamp"])
            if stamp != str(c["stamp"]) or int(g["keyframes"]) != len(b.keyframes):
                raise ValueError(f"{path} is a mixture of two saved maps")
            grid = GlobalGrid.from_arrays(g, [k.T_map_imu for k in b.keyframes])
            color.load(*(np.ascontiguousarray(c[k]) for k in COLOR))
            others = [Path(str(o)) for o in g["others"]] if "others" in g.files else []
        things = ObjectMap()
        if (path / "things.npz").exists():           # maps of older versions have none
            with np.load(path / "things.npz", allow_pickle=False) as t:
                if str(t["stamp"]) == stamp:
                    things = ObjectMap.from_arrays(t)
        out = [cls(color, b, grid, things, path)]
        for o in others:
            if (o / "grid.npz").exists() and o.resolve() != path.resolve():
                out += cls.load(o, color_config, backend_config)
        return out
