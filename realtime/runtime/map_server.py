"""Mapping half of the system: coloured map, loop closure, global grid, global planning, stored maps.

Nothing here is needed to avoid an obstacle, so nothing here has a deadline. It consumes the scans that the control
half has registered, in the order they were made, and answers with `guidance`.
"""
from __future__ import annotations

import numpy as np

from realtime import _core
from realtime.geometry import inv, transform
from realtime.mapping.backend import MapBackend
from realtime.mapping.global_grid import GlobalGrid
from realtime.navigation.navigator import GlobalPlanner
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.sensors.types import CameraModel

from .config import CoreConfig
from .latency import LatencyRecorder
from .messages import Guidance, PoseHistory, Report, ScanPacket


class MapServer:
    def __init__(self, config: CoreConfig, backend: MapBackend | None = None, recorder: LatencyRecorder | None = None):
        self.cfg = config
        self.lat = recorder or LatencyRecorder()
        self.color = _core.ColorMap(self.cfg.color)
        self.backend = backend or MapBackend(self.cfg.backend)
        self.grid = GlobalGrid()
        self.planner = GlobalPlanner(self.cfg.navigator)
        self.poses = PoseHistory()                    # of the IMU in the odometry frame, for images
        self.T_imu_body = inv(self.cfg.T_body_imu)
        self.packet: ScanPacket | None = None         # newest scan
        self.report = Report(0.0)                     # newest news from the control half
        self.scan_count = 0                           # scans written into the map
        self.cleared_voxels = 0
        self.on_corrections = self.apply_corrections  # called with the result of every loop closure
        self._keyframe = self._checked = None
        self._keyframe_variance = 0.0
        self._last_color: dict[int, float] = {}
        self._images: dict[int, tuple] = {}

    # ---- input --------------------------------------------------------------------------------
    def on_packet(self, p: ScanPacket):
        """Writes one registered scan into the map. Returns the keyframe it has completed, if any."""
        self.packet = p
        self.poses.add(p.trajectory)
        keyframe = None
        if not p.trusted:
            self.lat.count("map_paused")
        else:
            self.scan_count += 1
            with self.lat.span("map_insert"):
                T_mo = self.backend.T_map_odom
                static = np.delete(p.points, p.moving, 0) if len(p.moving) else p.points
                self.color.insert(transform(T_mo @ p.T_odom_imu, static), min(self.backend.current_id, 65535), self.scan_count)
                if self.cfg.clear_static_map and len(p.cleared):
                    self._clear(p.cleared, T_mo)
                drift = float(np.sqrt(max(0.0, p.sigma ** 2 - self._keyframe_variance)))
                keyframe = self.backend.add_scan(p.t, p.T_odom_imu, p.points, drift)
                if keyframe is not None:
                    self._keyframe, self._keyframe_variance = keyframe, p.sigma ** 2
                    self.grid.add(self.grid.make_patch(keyframe.id, p.local, p.T_odom_imu), keyframe.T_map_imu)
        self._fuse_pending()
        return keyframe

    def _clear(self, cells: np.ndarray, T_mo: np.ndarray) -> None:
        """Removes voxels that rays have passed through. The cells are aligned with the odometry frame. When a loop closure
        has rotated the map they are carried over by their centres."""
        c = self.cfg.local_map.cell
        if not np.allclose(T_mo, np.eye(4), atol=1e-9):
            cells = np.floor(transform(T_mo, (cells + 0.5) * c) / c).astype(np.int32)
        self.cleared_voxels += self.color.erase_cells(cells, c, max(0, self.scan_count - 5))

    def offer_image(self, camera_id: int, cam: CameraModel, image: np.ndarray, t: float, **kw) -> None:
        """Keeps the newest image per camera until a scan that covers its exposure time has arrived."""
        if t - self._last_color.get(camera_id, -np.inf) < self.cfg.color_period:
            return
        if camera_id in self._images:
            self.lat.count("image_replaced")
        self._images[camera_id] = (cam, image, t, kw)
        self._fuse_pending()

    def _fuse_pending(self) -> None:
        if self.packet is None:
            return
        for k, (cam, image, t, kw) in list(self._images.items()):
            if t <= self.packet.t:
                del self._images[k]
                self.on_image(k, cam, image, t, **kw)

    def on_image(self, camera_id: int, cam: CameraModel, image: np.ndarray, t: float, exposure: float = 0.0, readout: float = 0.0,
                 brightness: float = 0.0, force: bool = False):
        """Fuses an image taken at `t` (middle of the exposure). Call it once the scan covering `t` is in."""
        if not force and t - self._last_color.get(camera_id, -np.inf) < self.cfg.color_period:
            return None
        m = camera_motion(self.poses, cam, t)
        if m is None:
            self.lat.count("image_without_pose")
            return None
        if not self.packet.trusted:
            return None
        self._last_color[camera_id] = t
        T, w, v, _ = m
        with self.lat.span("color_fusion"):
            return self.color.integrate(image, core_camera(cam), self.backend.T_map_odom @ T, w, v, exposure, readout, brightness, camera_id)

    # ---- slow work ----------------------------------------------------------------------------
    def background(self, now: float) -> dict:
        """Loop closure and global planning. Call it a few times per second, then publish `guidance`."""
        info = {}
        kf = self._keyframe
        if kf is not None and kf is not self._checked:
            self._checked = kf
            with self.lat.span("loop_detect"):
                loop = self.backend.detect_loop(kf)
            if loop is not None:
                info["loop"] = loop
                if loop.accepted:
                    with self.lat.span("loop_apply"):
                        self.on_corrections(self.backend.optimize())
        p = self.packet
        if self.planner.goal is not None and p is not None:
            with self.lat.span("global_plan"):
                self.planner.update(now, self.grid, p.local, p.T_odom_imu, self.backend.T_map_odom, self.T_map_body()[:2, 3], self.report)
        return info

    def apply_corrections(self, corrections: list[np.ndarray]) -> None:
        self.color.reanchor(corrections)
        self.grid.recompose([k.T_map_imu for k in self.backend.keyframes])
        self.planner.invalidate()

    def T_map_body(self) -> np.ndarray:
        """Body pose in the map at the newest scan, not levelled."""
        return self.backend.T_map_odom @ self.packet.T_odom_imu @ self.T_imu_body

    def guidance(self, now: float) -> Guidance:
        p, g = self.packet, self.planner
        return Guidance(now, self.backend.T_map_odom.copy(), g.goal, g.path, g.exhausted, 0.0 if p is None else p.session, self.backend.localised,
                        0.0 if p is None else p.t)

    @property
    def nbytes(self) -> int:
        return self.color.bytes + self.backend.bytes() + self.grid.nbytes
