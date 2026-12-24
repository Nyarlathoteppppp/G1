"""Both halves of the system in one process, without threads and without I/O.

The lock-step simulator and the log replays drive this object; the robot runs the same two halves in two processes
(`runtime.app`). All times are host times in seconds and are passed in explicitly.
"""
from __future__ import annotations

import numpy as np

from realtime.mapping.backend import MapBackend
from realtime.navigation.navigator import Navigator, NavOutput

from .config import CoreConfig
from .front import FrontEnd, ScanOutput
from .latency import LatencyRecorder
from .map_server import MapServer

__all__ = ["CoreConfig", "RealtimeCore", "ScanOutput"]


def _of(part: str, name: str) -> property:
    return property(lambda self: getattr(getattr(self, part), name), lambda self, value: setattr(getattr(self, part), name, value))


class RealtimeCore:
    def __init__(self, config: CoreConfig | None = None, backend: MapBackend | None = None, recorder: LatencyRecorder | None = None,
                 stored: str | None = None):
        """`stored`: directory of a saved map to continue."""
        self.cfg = config or CoreConfig()
        self.lat = recorder or LatencyRecorder()
        self.front = FrontEnd(self.cfg, self.lat, session=1.0)        # 0 is that of a mapping half without a scan
        self.map = MapServer.load(self.cfg, stored, self.lat) if stored else MapServer(self.cfg, backend, self.lat)
        self.map.on_corrections = lambda c: self.apply_corrections(c)
        self._now = 0.0

    lio, local, legs, safety = (_of("front", n) for n in ("lio", "local", "legs", "safety"))
    last_scan, last_nav, last_safety, prediction = (_of("front", n) for n in ("last_scan", "last_nav", "last_safety", "prediction"))
    color, backend, grid, cleared_voxels, scan_count = (_of("map", n) for n in ("color", "backend", "grid", "cleared_voxels", "scan_count"))
    drift_sigma = property(lambda self: self.front.drift_sigma)
    nav = property(lambda self: Navigator(self.front.nav, self.map.planner, self._publish))

    def _publish(self) -> None:
        g = self.map.guidance(self._now)
        self.front.guidance = g
        self.front.nav.accept(g)

    @property
    def near_field(self) -> dict | None:
        return self.front.near.status() if self.front.near.present else None

    # ---- sensors ------------------------------------------------------------------------------
    def on_imu(self, rows: np.ndarray) -> None:
        self.front.on_imu(rows)

    def on_feet(self, t: float, feet_imu: np.ndarray, velocity: np.ndarray | None = None) -> None:
        self.front.on_feet(t, feet_imu, velocity)

    def on_depth(self, t: float, points_imu: np.ndarray, lens_imu: np.ndarray) -> None:
        self.front.on_depth(t, points_imu, lens_imu)

    def on_scan(self, scan) -> ScanOutput | None:
        out, packet = self.front.on_scan(scan)
        if packet is not None:
            out.keyframe = self.map.on_packet(packet)
        return out

    def offer_image(self, *a, **kw) -> None:
        self.map.offer_image(*a, **kw)

    def on_image(self, *a, **kw):
        return self.map.on_image(*a, **kw)

    # ---- background and control ---------------------------------------------------------------
    def background(self, now: float) -> dict:
        self._now = now
        self.map.report = self.front.report(now)
        info = self.map.background(now)
        self.front.guidance = self.map.guidance(now)
        return info

    def apply_corrections(self, corrections: list[np.ndarray]) -> None:
        self.map.apply_corrections(corrections)

    def plan(self, now: float) -> NavOutput | None:
        self._now = now
        return self.front.plan(now)

    def commit(self, nav: NavOutput, planned_at: float) -> None:
        self.front.commit(nav, planned_at)

    def guard(self, now: float, **external):
        return self.front.guard(now, **external)

    def body_pose(self, t: float):
        return self.front.body_pose(t)

    def body_pose_map(self) -> np.ndarray | None:
        s = self.front.snapshot
        p = None if s is None else self.front.body_pose(s.t)
        return None if p is None else self.map.backend.T_map_odom @ p[0]

    def status(self) -> dict:
        r = self.last_scan.lio if self.last_scan else None
        return {
            "scans": self.scan_count, "keyframes": len(self.backend.keyframes), "color_voxels": len(self.color),
            "colored": self.color.colored(1), "mode": self.nav.mode.value, "safety": self.safety.state.value,
            "blind_directions": r.ignored_directions if r else 0, "drift_sigma": round(min(self.drift_sigma, 99.0), 3),
            "goal_sigma": round(self.front.guidance.goal_sigma, 3) if self.front.guidance else None,
            "near_field": self.front.near.status(), "map_mb": round((self.map.nbytes + (r.map_bytes if r else 0)) / 1e6, 2),
        }
