"""The real-time core: odometry, local map, navigation and safety, without threads and without I/O.

The same object is driven by the threaded runtime, by the log replay and by the lock-step simulator, so
what is tested is what runs. All times are host times in seconds and are passed in explicitly.
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from realtime import _core
from realtime.geometry import inv, make, rot, transform, yaw_of
from realtime.localization.leg_odometry import LegConfig, LegOdometry
from realtime.mapping.backend import BackendConfig, MapBackend
from realtime.mapping.global_grid import GlobalGrid
from realtime.navigation.navigator import Navigator, NavigatorConfig, NavOutput
from realtime.navigation.reanchor import StampedPath
from realtime.runtime.latency import LatencyRecorder
from realtime.safety.supervisor import SafetyConfig, SafetyInput, SafetyOutput, SafetySupervisor
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.sensors.types import CameraModel


@dataclass
class CoreConfig:
    lio: _core.LioConfig = field(default_factory=_core.LioConfig)
    local_map: _core.LocalMapConfig = field(default_factory=_core.LocalMapConfig)
    color: _core.ColorMapConfig = field(default_factory=_core.ColorMapConfig)
    backend: BackendConfig = field(default_factory=BackendConfig)
    navigator: NavigatorConfig = field(default_factory=NavigatorConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    legs: LegConfig = field(default_factory=LegConfig)
    T_body_imu: np.ndarray = field(default_factory=lambda: np.eye(4))  # body: x forward, z up, origin on the vertical robot axis
    sensor_height: float = 1.24           # expected LiDAR IMU height above the ground, only a first guess [m]
    clear_static_map: bool = True         # remove voxels of the coloured map that rays have passed through
    color_period: float = 0.4             # at most one fused image per camera and period [s]
    control_latency: float = 0.08         # time until a command changes the motion [s]
    drift_window: float = 5.0             # the local map lives about this long; drift within it is what planning feels [s]
    imu_delay: float = 0.0                # IMU stamps are later than LiDAR stamps by this; removed here, once, for everything [s]
    max_scan_time: float = 0.25           # longer or empty scans mean wrong time units in the driver [s]
    min_scan_points: int = 200
    max_imu_gap: float = 0.1              # the odometry is not trusted across longer holes in the IMU stream [s]


@dataclass
class ScanOutput:
    t: float
    lio: _core.LioResult
    local: _core.LocalMapStats | None
    keyframe: object | None = None


class RealtimeCore:
    def __init__(self, config: CoreConfig | None = None, backend: MapBackend | None = None, recorder: LatencyRecorder | None = None):
        self.cfg = config or CoreConfig()
        self.lat = recorder or LatencyRecorder()
        self.lio = _core.Lio(self.cfg.lio)
        self.local = _core.LocalMap(self.cfg.local_map)
        self.color = _core.ColorMap(self.cfg.color)
        self.backend = backend or MapBackend(self.cfg.backend)
        self.grid = GlobalGrid()
        self.nav = Navigator(self.cfg.navigator)
        self.safety = SafetySupervisor(self.cfg.safety)
        self.legs = LegOdometry(self.cfg.legs)
        self.T_imu_body = inv(self.cfg.T_body_imu)
        self._gyro = np.zeros(3)
        self._sigma: deque = deque()                  # (time, position variance), to tell drift from an old, constant error
        self._keyframe_variance = 0.0
        self.last_scan: ScanOutput | None = None
        self.scan_count = 0
        self.prediction: StampedPath | None = None
        self._ground_offset: float | None = None      # ground height relative to the IMU, world vertical
        self._points_level: np.ndarray | None = None  # newest scan, levelled axes, IMU origin
        self._last_imu = -np.inf
        self._last_color: dict[int, float] = {}
        self._pending_loop = None
        self.cleared_voxels = 0
        self.last_nav: NavOutput | None = None
        self.last_nav_time = -np.inf
        self._images: dict[int, tuple] = {}
        self.last_safety: SafetyOutput | None = None

    # ---- sensors ------------------------------------------------------------------------------
    def on_imu(self, rows: np.ndarray) -> None:
        """rows: (N, 7) time [s], angular rate [rad/s], specific force [m/s^2], LiDAR IMU frame."""
        if len(rows):
            if self.cfg.imu_delay:
                rows = np.column_stack([rows[:, 0] - self.cfg.imu_delay, rows[:, 1:]])
            self.lio.add_imu_batch(rows)
            self._last_imu = float(rows[-1, 0])
            self._gyro = rows[-1, 1:4]

    def on_feet(self, t: float, feet_imu: np.ndarray, velocity: np.ndarray | None = None) -> None:
        """Positions of both soles in the IMU frame, IMU time. Optional: without them blank corridors end in a stop."""
        s = self.last_scan
        if s is None or not s.lio.ok:
            return
        self.legs.push(t, feet_imu, velocity, self._gyro - np.asarray(s.lio.gyro_bias), np.asarray(s.lio.T_world_imu)[2, :3])

    def scan_problem(self, scan) -> str | None:
        """Why a scan cannot be used. A driver that reports point times in other units fails here, not in the map."""
        span = scan.t_end - scan.t0
        if not np.isfinite(span) or not 0.0 < span <= self.cfg.max_scan_time:
            return "duration"
        if len(scan.xyz) < self.cfg.min_scan_points:
            return "too_few_points"
        lo, hi = float(np.min(scan.rel_time)), float(np.max(scan.rel_time))
        if not (-1e-3 <= lo and hi <= span + 1e-3):
            return "point_times"
        if self.last_scan is not None and scan.t_end <= self.last_scan.t:
            return "not_newer"
        return None

    def on_scan(self, scan) -> ScanOutput | None:
        """Registers a scan and updates the maps. Returns None for a scan that cannot be used; it is counted."""
        problem = self.scan_problem(scan)
        if problem is not None:
            self.lat.count("scan_" + problem)
            return None
        leg = self.legs.velocity(scan.t_end + self.cfg.lio.lidar_time_offset)
        if leg is not None:
            self.lio.add_velocity(*leg)
        with self.lat.span("lio"):
            r = self.lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        out = ScanOutput(r.t, r, None)
        if not r.ok or not r.levelled:
            self.last_scan = out
            return out
        self.scan_count += 1
        T = np.asarray(r.T_world_imu)
        pts_imu = self.lio.last_points_imu()
        pts = transform(T, pts_imu)
        origin = T[:3, 3] + T[:3, :3] @ self._lidar_origin
        self._points_level = pts - T[:3, 3].astype(np.float32)
        if self._ground_offset is None:
            self._ground_offset = self._first_ground(self._points_level)
            foot = self._foot(T)
            self.local.assume_free(foot[0], foot[1], 1.0, foot[2])
        with self.lat.span("local_map"):
            out.local = self.local.update(r.t, pts, origin, self._foot(T))
        self._track_ground(T)
        self._sigma.append((r.t, r.position_sigma ** 2))
        while r.t - self._sigma[0][0] > self.cfg.drift_window:
            self._sigma.popleft()
        if r.imu_gap > self.cfg.max_imu_gap:
            self.lat.count("imu_gap")
        if self.drift_sigma > self.cfg.safety.max_position_sigma:  # lost: what is written now would only spoil the map
            self.lat.count("map_paused")
            self.last_scan = out
            return out
        with self.lat.span("map_insert"):
            T_mo = self.backend.T_map_odom
            dyn = self.local.dynamic_index
            static = np.delete(pts, dyn, 0) if len(dyn) else pts
            self.color.insert(transform(T_mo, static), min(self.backend.current_id, 65535), self.scan_count)
            if self.cfg.clear_static_map:
                self._clear_static(T_mo)
            out.keyframe = self.backend.add_scan(r.t, T, pts_imu, float(np.sqrt(max(0.0, r.position_sigma ** 2 - self._keyframe_variance))))
            if out.keyframe is not None:
                self._keyframe_variance = r.position_sigma ** 2
                self.grid.add(self.grid.make_patch(out.keyframe.id, self.local, T), out.keyframe.T_map_imu)
        self.last_scan = out
        self._fuse_pending()
        return out

    @property
    def drift_sigma(self) -> float:
        """Growth of the position uncertainty over the last seconds [m]. Zero while LiDAR sees every direction."""
        return float(np.sqrt(max(0.0, self._sigma[-1][1] - min(v for _, v in self._sigma)))) if self._sigma else np.inf

    @property
    def _lidar_origin(self) -> np.ndarray:
        return np.asarray(self.cfg.lio.T_imu_lidar)[:3, 3]

    def _clear_static(self, T_mo: np.ndarray) -> None:
        cells = self.local.take_cleared()
        if not len(cells):
            return
        # The local map is aligned with the odometry frame. When a loop closure has rotated the map, the
        # cleared cells are carried over by their centres on a slightly smaller grid.
        c = self.cfg.local_map.cell
        if np.allclose(T_mo, np.eye(4), atol=1e-9):
            self.cleared_voxels += self.color.erase_cells(cells, c, max(0, self.scan_count - 5))
            return
        q = np.floor(transform(T_mo, (cells + 0.5) * c) / c).astype(np.int32)
        self.cleared_voxels += self.color.erase_cells(q, c, max(0, self.scan_count - 5))

    def _first_ground(self, lev: np.ndarray) -> float:
        near = lev[np.linalg.norm(lev[:, :2], axis=1) < 3.0]
        near = near[np.abs(near[:, 2] + self.cfg.sensor_height) < 0.5]
        if len(near) < 30:
            return -self.cfg.sensor_height
        h, e = np.histogram(near[:, 2], bins=np.arange(-self.cfg.sensor_height - 0.5, -self.cfg.sensor_height + 0.5, 0.02))
        k = int(np.argmax(np.convolve(h, np.ones(3), "same")))
        m = np.abs(near[:, 2] - (e[k] + 0.01)) < 0.04
        return float(np.median(near[m, 2]))

    def _foot(self, T: np.ndarray) -> np.ndarray:
        p = (T @ self.T_imu_body)[:3, 3]
        return np.array([p[0], p[1], T[2, 3] + self._ground_offset])

    def _track_ground(self, T: np.ndarray) -> None:
        """Follows the ground the robot stands on, so that crouching or ramps do not break the height logic."""
        g, s, o, c = self.local.ground, self.local.state, np.asarray(self.local.grid_origin), self.cfg.local_map.cell
        x, y = np.floor((self._foot(T)[:2] - o) / c).astype(int)
        r = int(0.35 / c)
        w = g[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1][s[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1] == 1]
        if len(w) > 10:
            d = float(np.median(w)) - T[2, 3] - self._ground_offset
            self._ground_offset += float(np.clip(d, -0.03, 0.03)) * 0.5

    def offer_image(self, camera_id: int, cam: CameraModel, image: np.ndarray, t: float, **kw) -> None:
        """Keeps the newest image per camera until a scan that covers its exposure time has been registered."""
        if t - self._last_color.get(camera_id, -np.inf) < self.cfg.color_period:
            return
        if camera_id in self._images:
            self.lat.count("image_replaced")
        self._images[camera_id] = (cam, image, t, kw)
        self._fuse_pending()

    def _fuse_pending(self) -> None:
        if self.last_scan is None:
            return
        for k, (cam, image, t, kw) in list(self._images.items()):
            if t <= self.last_scan.t:
                del self._images[k]
                self.on_image(k, cam, image, t, **kw)

    def on_image(self, camera_id: int, cam: CameraModel, image: np.ndarray, t: float, exposure: float = 0.0, readout: float = 0.0,
                 brightness: float = 0.0, force: bool = False):
        """Fuses an image taken at `t` (middle of the exposure). Call it once the scan covering `t` is in."""
        if not force and t - self._last_color.get(camera_id, -np.inf) < self.cfg.color_period:
            return None
        m = camera_motion(self.lio, cam, t)
        if m is None or self.last_scan is None or not self.last_scan.lio.levelled:
            return None
        self._last_color[camera_id] = t
        T, w, v, _ = m
        with self.lat.span("color_fusion"):
            return self.color.integrate(image, core_camera(cam), self.backend.T_map_odom @ T, w, v, exposure, readout, brightness, camera_id)

    # ---- background ---------------------------------------------------------------------------
    def background(self, now: float) -> dict:
        """Loop closure and global planning. In the threaded runtime this runs outside the control path."""
        info = {}
        kf = self.last_scan.keyframe if self.last_scan else None
        if kf is not None and kf is not self._pending_loop:
            self._pending_loop = kf
            with self.lat.span("loop_detect"):
                loop = self.backend.detect_loop(kf)
            if loop is not None:
                info["loop"] = loop
                if loop.accepted:
                    with self.lat.span("loop_apply"):
                        self.apply_corrections(self.backend.optimize())
        if self.nav.goal is not None and self._ground_offset is not None:
            T = self.body_pose_map()
            if T is not None:
                with self.lat.span("global_plan"):
                    self.nav.plan_global(now, self.grid, self.local, np.asarray(self.last_scan.lio.T_world_imu), self.backend.T_map_odom, T[:2, 3])
        return info

    def apply_corrections(self, corrections: list[np.ndarray]) -> None:
        self.color.reanchor(corrections)
        self.grid.recompose([k.T_map_imu for k in self.backend.keyframes])

    # ---- poses --------------------------------------------------------------------------------
    def body_pose(self, t: float) -> tuple[np.ndarray, np.ndarray, float] | None:
        """Levelled body pose in the odometry frame, planar velocity in the body frame (vx vy wz) and pose age."""
        s = self.lio.state_at(t)
        if s is None:
            return None
        T_wi, v_w, w_i, age = s
        T = T_wi @ self.T_imu_body
        yaw = yaw_of(T[:3, :3])
        w_w = T_wi[:3, :3] @ w_i
        v = v_w + np.cross(w_w, T[:3, 3] - T_wi[:3, 3])
        L = make(rot("z", yaw), [T[0, 3], T[1, 3], T_wi[2, 3] + (self._ground_offset or -self.cfg.sensor_height)])
        vb = L[:3, :3].T @ v
        return L, np.array([vb[0], vb[1], w_w[2]]), age

    def body_pose_map(self) -> np.ndarray | None:
        if self.last_scan is None or not self.last_scan.lio.levelled:
            return None
        p = self.body_pose(self.last_scan.t)
        return None if p is None else self.backend.T_map_odom @ p[0]

    def tilt(self) -> float:
        up = np.asarray(self.last_scan.lio.T_world_imu)[:3, :3] @ self.cfg.T_body_imu[:3, :3].T @ np.array([0, 0, 1.0])
        return float(np.arccos(np.clip(up[2], -1, 1)))

    # ---- control ------------------------------------------------------------------------------
    def plan(self, now: float) -> NavOutput | None:
        """Local plan for a command that takes effect at now + control_latency. Runs at 10-20 Hz."""
        if self.last_scan is None or not self.last_scan.lio.levelled:
            return None
        te = now + self.cfg.control_latency
        p = self.body_pose(te)
        if p is None:
            return None
        T, v, _ = p
        with self.lat.span("local_plan"):
            return self.nav.step(now, self.local, T, v, self.backend.T_map_odom, te - self.last_scan.t, self.prediction)

    def commit(self, nav: NavOutput, planned_at: float) -> None:
        """Hands a finished plan to the safety gate. Kept apart from `plan` because planning takes time."""
        self.last_nav, self.last_nav_time = nav, planned_at

    def guard(self, now: float, **external) -> SafetyOutput:
        """Safety gate, runs at the command rate. `external`: remote_active, estop, robot_state_age, ..."""
        s = self.last_scan
        lidar_age = now - s.t if s is not None else np.inf
        nav = self.last_nav
        p = self.body_pose(now) if s is not None and s.lio.levelled else None
        pts = None
        if p is not None and self._points_level is not None:
            # Raw points of the newest scan, moved to where the robot is now.
            T_scan = np.asarray(s.lio.T_world_imu)
            d = self._points_level[:, :2] + (T_scan[:2, 3] - p[0][:2, 3]).astype(np.float32)
            yaw = yaw_of(p[0])
            c, n = np.float32(np.cos(yaw)), np.float32(np.sin(yaw))
            pts = np.column_stack([c * d[:, 0] + n * d[:, 1], -n * d[:, 0] + c * d[:, 1], self._points_level[:, 2] - np.float32(self._ground_offset)])
        rate = 0.0
        if p is not None:
            st = self.lio.state_at(now)
            w_w = st[0][:3, :3] @ st[2]
            rate = float(np.linalg.norm(w_w[:2]))
        r = s.lio if s is not None else None
        x = SafetyInput(
            now=now, lidar_age=lidar_age, imu_age=now - self._last_imu,
            command=nav.command if nav is not None else np.zeros(3),
            command_age=now - self.last_nav_time if nav is not None else np.inf,
            match_ratio=r.matched / max(1, r.points_match) if r is not None and r.levelled else 0.0,
            position_sigma=self.drift_sigma,
            localisation_ok=bool(r is not None and r.ok and r.levelled and r.imu_gap <= self.cfg.max_imu_gap), tilt=self.tilt() if p is not None else 0.0, body_rate=rate,
            velocity=p[1] if p is not None else np.zeros(3), points_body=pts, points_age=lidar_age, **external)
        with self.lat.span("safety"):
            self.last_safety = self.safety.step(x)
        return self.last_safety

    def status(self) -> dict:
        r = self.last_scan.lio if self.last_scan else None
        return {
            "scans": self.scan_count, "keyframes": len(self.backend.keyframes), "color_voxels": len(self.color),
            "colored": self.color.colored(1), "mode": self.nav.mode.value, "safety": self.safety.state.value,
            "blind_directions": r.ignored_directions if r else 0, "drift_sigma": round(min(self.drift_sigma, 99.0), 3),
            "map_mb": round((self.color.bytes + self.backend.bytes() + self.grid.nbytes + (r.map_bytes if r else 0)) / 1e6, 2),
        }
