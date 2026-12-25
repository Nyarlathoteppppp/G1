"""Mapping half of the system: coloured map, loop closure, global grid, global planning, stored maps.

Nothing here is needed to avoid an obstacle, so nothing here has a deadline. It consumes the scans that the control
half has registered, in the order they were made, and answers with `guidance`.
"""
from __future__ import annotations

import secrets
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.geometry import inv, rotation_angle, transform
from realtime.mapping.backend import MapBackend
from realtime.mapping.global_grid import GlobalGrid
from realtime.navigation.navigator import GlobalPlanner
from realtime.semantic_memory.objects import ObjectMap
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.sensors.types import CameraModel

from .config import CoreConfig
from .latency import LatencyRecorder
from .messages import Guidance, PoseHistory, Report, ScanPacket
from .search import ObjectSearch, Semantics


class MapServer:
    def __init__(self, config: CoreConfig, backend: MapBackend | None = None, recorder: LatencyRecorder | None = None):
        self.cfg = config
        self.lat = recorder or LatencyRecorder()
        self.color = _core.ColorMap(self.cfg.color)
        self.backend = backend or MapBackend(self.cfg.backend)
        self.grid = GlobalGrid()
        self.planner = GlobalPlanner(self.cfg.navigator)
        self.poses = PoseHistory(30.0)                # of the IMU in the odometry frame, for images and late answers of models
        self.things = ObjectMap()                     # what the detector has seen, searchable by words
        self.semantics: Semantics | None = None       # only with a detector, see `look_with`
        self.search: ObjectSearch | None = None       # running or last task "go to the X"
        self.packet: ScanPacket | None = None         # newest scan
        self.report = Report(0.0)                     # newest news from the control half
        self.scan_count = 0                           # scans written into the map
        self.cleared_voxels = 0
        self.on_corrections = self.apply_corrections  # called with the result of every loop closure
        self._keyframe = self._checked = None
        self._keyframe_variance = 0.0
        self._last_color: dict[int, float] = {}
        self._images: dict[int, tuple] = {}
        self._held: list = []                         # grid patches made before the robot knew where it is in the stored map
        self._guess: np.ndarray | None = None         # last answer of the relocalisation, waits for a second one that agrees
        self._next_search = -np.inf

    # ---- input --------------------------------------------------------------------------------
    def on_packet(self, p: ScanPacket):
        """Writes one registered scan into the map. Returns the keyframe it has completed, if any."""
        if self.packet is not None and p.session != self.packet.session:
            self.new_session()                        # the odometry has started anew, or its process has
        self.packet = p
        self.poses.add(p.trajectory)
        keyframe = None
        if not p.trusted:
            self.lat.count("map_paused")
        else:
            self.scan_count += 1
            with self.lat.span("map_insert"):
                T_mo = self.backend.T_map_odom
                if self.backend.localised:
                    static = np.delete(p.points, p.moving, 0) if len(p.moving) else p.points
                    self.color.insert(transform(T_mo @ p.T_odom_imu, static), min(self.backend.current_id, 65535), self.scan_count)
                    if self.cfg.clear_static_map and len(p.cleared):
                        self._clear(p.cleared, T_mo)
                drift = float(np.sqrt(max(0.0, p.sigma ** 2 - self._keyframe_variance)))
                keyframe = self.backend.add_scan(p.t, p.T_odom_imu, p.points, drift)
                if keyframe is not None:
                    self._keyframe, self._keyframe_variance = keyframe, p.sigma ** 2
                    self._held.append(self.grid.make_patch(keyframe.id, p.local, p.T_odom_imu))
                if self.backend.localised:
                    for patch in self._held:
                        self.grid.add(patch, self.backend.keyframes[patch.keyframe].T_map_imu)
                    self._held.clear()
        if self.semantics is not None:
            with self.lat.span("semantic_scan"):
                self.semantics.on_scan(p)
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
        """Keeps the newest image per camera until a scan that covers its exposure time has arrived. `t`: stamp of the image."""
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
            if t + cam.time_offset <= self.packet.t:
                del self._images[k]
                self.on_image(k, cam, image, t, **kw)

    def on_image(self, camera_id: int, cam: CameraModel, image: np.ndarray, t: float, exposure: float = 0.0, brightness: float = 0.0, force: bool = False):
        """Fuses an image with the stamp `t`. Call it once the scan that covers the exposure is in."""
        if not force and t - self._last_color.get(camera_id, -np.inf) < self.cfg.color_period:
            return None
        m = camera_motion(self.poses, cam, t + cam.time_offset)
        if m is None:
            self.lat.count("image_without_pose")
            return None
        if not self.packet.trusted or not self.backend.localised:
            return None
        self._last_color[camera_id] = t
        T, w, v, _ = m
        if self.semantics is not None:
            with self.lat.span("semantic_view"):
                self.semantics.on_image(cam, image, t + cam.time_offset, T, w)
        with self.lat.span("color_fusion"):
            return self.color.integrate(image, core_camera(cam), self.backend.T_map_odom @ T, w, v, exposure, cam.readout_time, brightness, camera_id)

    # ---- slow work ----------------------------------------------------------------------------
    def background(self, now: float) -> dict:
        """Loop closure and global planning. Call it a few times per second, then publish `guidance`."""
        info = {}
        if not self.backend.localised:
            self._find_robot(now)
            return info
        kf = self._keyframe
        if kf is not None and kf is not self._checked:
            self._checked = kf
            with self.lat.span("loop_detect"):
                loop = self.backend.detect_loop(kf)
            if loop is not None:
                info["loop"] = loop
                if loop.accepted:
                    with self.lat.span("loop_optimize"):
                        corrections = self.backend.optimize()
                    if corrections is not None:
                        with self.lat.span("loop_apply"):
                            self.on_corrections(corrections)
        p = self.packet
        if self.semantics is not None and p is not None:
            with self.lat.span("semantic_step"):
                self.semantics.step(now)
                if self.search is not None:
                    self.search.step(now)
        if self.planner.goal is not None and p is not None:
            with self.lat.span("global_plan"):
                self.planner.update(now, self.grid, p.local, p.T_odom_imu, self.backend.T_map_odom, self.T_map_body()[:2, 3], self.report)
        return info

    def apply_corrections(self, corrections: list[np.ndarray]) -> None:
        self.color.reanchor(corrections)
        poses = [k.T_map_imu for k in self.backend.keyframes]
        self.grid.recompose(poses)
        self.things.reanchor(corrections)
        before = np.array([(inv(c) @ T)[:2, 3] for c, T in zip(corrections, poses)])

        def shift(p):
            return corrections[int(np.argmin(np.linalg.norm(before - p[:2], axis=1)))]
        self.planner.follow(shift)
        if self.search is not None:
            self.search.move(shift)

    # ---- things -------------------------------------------------------------------------------
    def look_with(self, detector, config=None) -> None:
        """Starts filling the object map. `detector`: see `Semantics`."""
        self.semantics = Semantics(self, detector, config)

    def find(self, phrase: str, now: float, config=None) -> ObjectSearch:
        """Goes to a thing given by a short English noun phrase, exploring when it is not known yet."""
        if self.semantics is None:
            raise ValueError("no detector is running")
        if not phrase.strip():
            raise ValueError("empty phrase")
        self.search = ObjectSearch(self.semantics, phrase.strip(), now, config)
        return self.search

    # ---- sessions and storage -----------------------------------------------------------------
    def new_session(self) -> None:
        """The odometry has started anew. The map stays, but the robot has to be found in it before it is used."""
        self.backend.start_session()
        self.planner.cancel()
        self.poses.clear()
        self._images.clear(), self._held.clear()
        self.packet = self._keyframe = self._checked = self._guess = None
        self._keyframe_variance = 0.0
        if self.semantics is not None:
            self.semantics.clear()

    def _find_robot(self, now: float) -> None:
        """Ties the new session to the stored map once two searches with different scans agree."""
        c = self.backend.recent_cloud()
        if now < self._next_search or c is None:
            return
        self._next_search = now + 1.5
        cloud, T_odom_imu = c
        with self.lat.span("relocalise"):
            r = self.backend.relocalize(cloud, T_odom_imu)
        self.lat.count("relocalise_found" if r.ok else "relocalise_no_match")
        if not r.ok:
            self._guess = None
            return
        T, last = r.T_map_imu @ inv(T_odom_imu), self._guess
        self._guess = T
        if last is not None:
            d = inv(last @ T_odom_imu) @ r.T_map_imu
            if np.linalg.norm(d[:3, 3]) < 0.3 and rotation_angle(d[:3, :3]) < 0.05:
                self.backend.anchor(r.T_map_imu, T_odom_imu)     # nothing of this session is in the map yet, so nothing has to move
                self._guess = None

    def resume(self, g: Guidance, p: ScanPacket) -> None:
        """Takes over from a mapping process that has died: same odometry, so its map frame and its goal still hold."""
        T_map_imu = g.T_map_odom @ p.T_odom_imu
        self.backend.anchor(T_map_imu, p.T_odom_imu)
        self.planner.take_over(g.goal)

    def save(self, path: str | Path) -> None:
        self.storage(path)()

    def storage(self, path: str | Path):
        """Copies the map and returns a function that writes it to a directory, which may run in another thread. Files are
        replaced one by one; `stamp` tells whether they belong together."""
        path, stamp = Path(path), np.array(secrets.token_hex(8))
        write_graph = self.backend.storage(path)
        c, grid, n, things = self.color.extract(), self.grid.arrays(), len(self.backend.keyframes), self.things.arrays()

        def write() -> None:
            write_graph()
            for name, arrays in (("grid", grid), ("things", things), ("color", {k: c[k] for k in ("xyz", "rgb", "info", "hits", "views", "owner")})):
                tmp = path / f"{name}.tmp.npz"
                np.savez_compressed(tmp, stamp=stamp, keyframes=n, **arrays)
                tmp.replace(path / f"{name}.npz")
        return write

    @classmethod
    def load(cls, config: CoreConfig, path: str | Path, recorder: LatencyRecorder | None = None) -> "MapServer":
        """Continues a stored map. The robot is not localised in it until its first scans have been matched."""
        path = Path(path)
        m = cls(config, MapBackend.load(path, config.backend), recorder)
        with np.load(path / "grid.npz", allow_pickle=False) as g, np.load(path / "color.npz", allow_pickle=False) as c:
            if g["stamp"] != c["stamp"] or int(g["keyframes"]) != len(m.backend.keyframes):
                raise ValueError(f"{path} is a mixture of two saved maps")
            m.grid = GlobalGrid.from_arrays(g, [k.T_map_imu for k in m.backend.keyframes])
            m.color.load(*(np.ascontiguousarray(c[k]) for k in ("xyz", "rgb", "info", "hits", "views", "owner")))
            stamp = str(g["stamp"])
        if (path / "things.npz").exists():       # maps of older versions have none
            with np.load(path / "things.npz", allow_pickle=False) as t:
                if str(t["stamp"]) == stamp:
                    m.things = ObjectMap.from_arrays(t)
        return m

    def T_map_body(self) -> np.ndarray:
        """Body pose in the map at the newest scan, not levelled."""
        return self.backend.T_map_odom @ self.packet.T_odom_imu @ self.packet.T_imu_body

    def guidance(self, now: float) -> Guidance:
        p, g, known = self.packet, self.planner, self.backend.localised
        return Guidance(now, self.backend.T_map_odom.copy(), g.goal if known else None, g.path if known else None, g.exhausted,
                        0.0 if p is None else p.session, known, 0.0 if p is None else p.t, self.goal_sigma() if known else 0.0)

    def goal_sigma(self) -> float:
        """Uncertainty of the goal relative to the robot [m]. A goal that was seen long ago is off by the drift since then."""
        g, frames = self.planner.goal, self.backend.keyframes
        if g is None or g.position is None or not frames or self.packet is None:
            return 0.0
        k = int(np.argmin([np.sum((f.T_map_imu[:2, 3] - np.asarray(g.position)[:2]) ** 2) for f in frames]))
        return float(np.sqrt(self.backend.relative_sigma()[k] ** 2 + max(0.0, self.packet.sigma ** 2 - self._keyframe_variance)))

    @property
    def nbytes(self) -> int:
        return self.color.bytes + self.backend.bytes() + self.grid.nbytes
