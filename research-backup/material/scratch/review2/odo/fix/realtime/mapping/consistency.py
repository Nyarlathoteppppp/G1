"""Does what the robot sees contradict what a stored map says about the same place?

A scan can fit a stored map well at a wrong place: corridors look alike, and a building turned by half a turn often
fits itself. The share of matching points cannot tell this, because it only counts what agrees. Two kinds of evidence
speak against a pose and are nearly absent at the right one:

    new        upright structure where the map knows free ground, such as a wall in what should be a doorway
    missing    mapped structure that the rays pass through, with nothing measured near it

Both are lengths in the ground plan. People and moved furniture add a little to them, a wrong place adds metres.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .global_grid import FREE, GlobalGrid


@dataclass
class ConsistencyConfig:
    low: float = 0.35                # upright structure: heights above the ground [m]
    high: float = 2.2
    clear: float = 0.15              # free ground counts from this distance to the next mapped obstacle on [m]
    near: float = 0.25               # a mapped surface is missing when the scan has nothing within this distance [m]
    skip_start: float = 0.6          # parts of a ray that are not checked: at the robot ...
    skip_end: float = 0.45           # ... and before the surface it has hit, where it runs along a wall at a small angle [m]
    min_hits: int = 3                # of a voxel of the map
    allowed: float = 0.8             # a person or a closed door [m]
    allowed_share: float = 0.07      # of the structure that agrees


@dataclass
class Consistency:
    common: float                    # upright structure that the scan and the map have in common [m]
    new: float
    missing: float
    limit: float
    points: np.ndarray | None = None # per point of the scan: 1 agrees with the map, -1 stands on free ground, 0 neither

    @property
    def conflict(self) -> float:
        return self.new + self.missing

    @property
    def ok(self) -> bool:
        return self.conflict <= self.limit

    def ok_beside(self, other: "Consistency") -> bool:
        """Whether this place stays possible although the scan fits at the other one. People next to the robot are new here, and
        there they may stand where nothing is known. Only new structure that the map has at the other place speaks against this one."""
        new = self.points < 0
        return self.missing + self.new * float((other.points[new] > 0).mean() if new.any() else 0.0) <= self.limit


class ConsistencyCheck:
    """`grid` and `color` must not contain anything from the running session, otherwise the scan is compared with itself."""

    def __init__(self, grid: GlobalGrid, color, config: ConsistencyConfig | None = None):
        self.color, self.cfg, self.cell = color, config or ConsistencyConfig(), grid.cell
        self.state, self.esdf, self.origin = grid.snapshot()

    def __call__(self, T_map_imu: np.ndarray, cloud_imu: np.ndarray, ground: float) -> Consistency:
        """`ground`: height of the ground in the map at this pose [m]."""
        from scipy.spatial import cKDTree

        c = self.cfg
        p = (cloud_imu @ T_map_imu[:3, :3].T + T_map_imu[:3, 3]).astype(np.float32)
        h = p[:, 2] - ground
        upright, eye = (h > c.low) & (h < c.high), T_map_imu[:3, 3]
        up = p[upright]
        seen = self._count(up[:, :2]) >= 2
        close = self.esdf < c.clear + 0.5 * self.cell
        fits = seen & (self.state >= FREE) & close
        odd = seen & (self.state == FREE) & (self.esdf > c.clear)
        common, new = float(fits.sum()) * self.cell, float(odd.sum()) * self.cell
        k, inside = self._cells(p[:, :2])
        points = np.zeros(len(p), np.int8)
        # What is measured just behind the surface of a mapped wall falls into cells that nobody has seen, but the wall explains it.
        points[inside] = (seen & close)[k[:, 1], k[:, 0]].astype(np.int8) - odd[k[:, 1], k[:, 0]]
        points[~upright] = 0
        d, missing = self.color.first_solid(eye, up, c.skip_end, c.min_hits), 0.0
        hit = d > c.skip_start
        if hit.any():
            ray = up[hit] - eye
            w = eye + ray * (d[hit] / np.linalg.norm(ray, axis=1))[:, None]
            w = w[~np.isfinite(cKDTree(p).query(w, distance_upper_bound=c.near)[0])]
            missing = float((self._count(w[:, :2]) >= 2).sum()) * self.cell
        return Consistency(common, new, missing, max(c.allowed, c.allowed_share * common), points)

    def _cells(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        k = np.floor((xy - self.origin) / self.cell).astype(int)
        inside = (k >= 0).all(1) & (k[:, 0] < self.state.shape[1]) & (k[:, 1] < self.state.shape[0])
        return k[inside], inside

    def _count(self, xy: np.ndarray) -> np.ndarray:
        out, (k, _) = np.zeros(self.state.shape, np.int32), self._cells(xy)
        np.add.at(out, (k[:, 1], k[:, 0]), 1)
        return out
