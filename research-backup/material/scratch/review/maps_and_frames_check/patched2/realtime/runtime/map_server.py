"""Mapping half of the system: coloured map, loop closure, global grid, global planning, stored maps.

Nothing here is needed to avoid an obstacle, so nothing here has a deadline. It consumes the scans that the control
half has registered, in the order they were made, and answers with `guidance`.
"""
from __future__ import annotations

import secrets
import time
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.geometry import inv, transform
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
from .stored import COLOR, StoredMap, map_writer, older


class MapServer:
    """The running map can always be used. `stored` holds the maps in which the robot has not been recognised yet."""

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
        self.stored: list[StoredMap] = []
        self.frame = f"t{time.time_ns():016x}"             # name of the map frame, see `StoredMap`
        self._turn, self._next_search = 0, -np.inf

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
                static = np.delete(p.points, p.moving, 0) if len(p.moving) else p.points
                self.color.insert(transform(T_mo @ p.T_odom_imu, static), min(self.backend.current_id, 65535), self.scan_count)
                if self.cfg.clear_static_map and len(p.cleared):
                    self._clear(p.cleared, T_mo)
                keyframe = self._add_patch(self.backend.add_scan(p.t, p.T_odom_imu, p.points, self._drift()))
        if self.semantics is not None:
            with self.lat.span("semantic_scan"):
                self.semantics.on_scan(p)
        self._fuse_pending()
        return keyframe

    def _drift(self) -> float:
        """Position error since the last keyframe that the odometry knows it cannot see [m]."""
        return float(np.sqrt(max(0.0, self.packet.sigma ** 2 - self._keyframe_variance)))

    def _add_patch(self, keyframe):
        if keyframe is not None:
            p = self.packet
            self._keyframe, self._keyframe_variance = keyframe, p.sigma ** 2
            self.grid.add(self.grid.make_patch(keyframe.id, p.local, p.T_odom_imu), keyframe.T_map_imu)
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
        if not self.packet.trusted:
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
        if self.stored:
            self._recognise(now)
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
        if self.packet is not None:                   # the last correction belongs to the place where the robot is
            poses = poses + [self.backend.T_map_odom @ self.packet.T_odom_imu]
        before = np.array([(inv(c) @ T)[:2, 3] for c, T in zip(corrections, poses)])

        def shift(p):
            return corrections[int(np.argmin(np.linalg.norm(before - p[:2], axis=1)))]
        self.planner.follow(shift)
        if self.search is not None:
            self.search.move(shift)

    # ---- things -------------------------------------------------------------------------------
    def look_with(self, detector, config=None) -> None:
        """Starts filling the object map. `detector`: see `Semantics`."""
        self.semantics = Semantics(self, detector, config or self.cfg.semantics)

    def find(self, phrase: str, now: float, config=None) -> ObjectSearch:
        """Goes to a thing given by a short English noun phrase, exploring when it is not known yet."""
        if self.semantics is None:
            raise ValueError("no detector is running")
        if not phrase.strip():
            raise ValueError("empty phrase")
        self.search = ObjectSearch(self.semantics, phrase.strip(), now, config or self.cfg.search)
        return self.search

    # ---- sessions and storage -----------------------------------------------------------------
    def new_session(self) -> None:
        """The odometry has started anew. The map so far is put aside until the robot is recognised in it."""
        if self.backend.keyframes:
            self.stored.append(StoredMap(self.color, self.backend, self.grid, self.things, self.frame))
        self.frame = f"t{time.time_ns():016x}"
        self.color, self.backend, self.grid, self.things = _core.ColorMap(self.cfg.color), MapBackend(self.cfg.backend), GlobalGrid(), ObjectMap()
        self.planner.cancel()
        self.poses.clear()
        self._images.clear()
        self.packet = self._keyframe = self._checked = None
        self._keyframe_variance = 0.0
        for s in self.stored:
            s.forget()
        if self.semantics is not None:
            self.semantics.clear()

    @property
    def joined(self) -> bool:
        """Whether coordinates of the stored maps have a meaning for the robot."""
        return not any(older(s.frame, self.frame) for s in self.stored)

    def _recognise(self, now: float) -> None:
        c = self.backend.recent_cloud()
        if now < self._next_search or c is None:
            return
        self._turn += 1
        s = self.stored[self._turn % len(self.stored)]
        start = time.perf_counter()
        with self.lat.span("recognise"):
            T = s.look(now, c[0], self.backend.T_map_odom @ c[1])
        self._next_search = now + max(1.0, 3 * (time.perf_counter() - start))
        if T is not None:
            with self.lat.span("join"):
                self.join(s, T)

    def join(self, s: StoredMap, T: np.ndarray) -> None:
        """The running map moves by T into the frame of a stored one, like after a loop closure, and takes over its content."""
        self.stored.remove(s)
        if self.packet is not None:
            self._add_patch(self.backend.close_keyframe(self.packet.t, self._drift()))
        newest, keep = len(self.backend.keyframes) - 1, older(self.frame, s.frame)
        if keep:                                      # the older frame is the one whose coordinates are known
            s.move(inv(T))
            T = np.eye(4)
        else:
            self.frame = s.frame
            self.on_corrections(self.backend.move(T))
        last = max(0, len(s.backend.keyframes) - 1)   # it was put aside or stored while its last keyframe was open
        n, c = self.backend.join(s.backend, keep), s.color.extract()
        self.color.load(*(c[k] for k in COLOR[:-1]), np.minimum(c["owner"], last) + n)
        self.grid.join(s.grid, n, [k.T_map_imu for k in self.backend.keyframes])
        s.things.owner, s.things.looked.owner = np.minimum(s.things.owner, last), np.minimum(s.things.looked.owner, last)
        self.things.join(s.things, n)
        if self.semantics is not None:
            self.semantics.move(T, newest)
        for o in self.stored:
            o.forget()
        self.lat.count("recognised")

    def resume(self, g: Guidance, now: float) -> None:
        """Takes over from a mapping process that has died: same odometry, so its map frame and its task still hold."""
        same = [s for s in self.stored if s.frame == g.frame]        # its last autosave, or the map it had been started with
        if same:
            self.join(same[0], g.T_map_odom)
        else:
            self.backend.move(g.T_map_odom)
            self.frame = g.frame
        self.planner.take_over(g.goal)
        if g.phrase and self.semantics is not None:
            self.find(g.phrase, now)

    def save(self, path: str | Path) -> None:
        self.storage(path)()

    def storage(self, path: str | Path):
        """Copies the map and returns a function that writes it to a directory, see `map_writer`. Maps that were put aside in
        this run are written next to it, once, because they do not change any more."""
        path = Path(path)
        jobs, others = [], []
        for s in self.stored:                        # a map that lies here, or is only a part of another directory, is written next to the new one
            here = s.path is None or s.path.resolve() == path.resolve() or s.path.name.startswith("aside_")
            others.append(path / f"aside_{s.frame}" if here else s.path)
            if here and others[-1] not in s.copies and not (s.path is not None and s.path.resolve() == others[-1].resolve()):
                jobs.append((s, others[-1], map_writer(others[-1], s.color, s.backend, s.grid, s.things, s.frame)))
        last = map_writer(path, self.color, self.backend, self.grid, self.things, self.frame, others)

        def write() -> None:
            for s, where, job in jobs:
                job()
                s.copies.add(where)
            last()
        return write

    @classmethod
    def load(cls, config: CoreConfig, path: str | Path, recorder: LatencyRecorder | None = None) -> "MapServer":
        """Starts with an empty map and the stored one beside it, see `stored.py`."""
        m = cls(config, recorder=recorder)
        m.stored = StoredMap.load(path, config.color, config.backend)
        return m

    def ground(self) -> float:
        """Height of the ground under the robot in the map [m]."""
        return float((self.backend.T_map_odom @ self.packet.T_odom_imu)[2, 3] + self.packet.ground_offset)

    def T_map_body(self) -> np.ndarray:
        """Body pose in the map at the newest scan, not levelled."""
        return self.backend.T_map_odom @ self.packet.T_odom_imu @ self.packet.T_imu_body

    def guidance(self, now: float) -> Guidance:
        p, g = self.packet, self.planner
        return Guidance(now, self.backend.T_map_odom.copy(), g.goal, g.path, g.exhausted, 0.0 if p is None else p.session, self.joined,
                        0.0 if p is None else p.t, self.goal_sigma(), self.frame, "" if self.search is None or self.search.done else self.search.phrase)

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
