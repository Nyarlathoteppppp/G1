"""Mapping half of the system: coloured map, loop closure, global grid, global planning, stored maps.

Nothing here is needed to avoid an obstacle, so nothing here has a deadline. It consumes the scans that the control
half has registered, in the order they were made, and answers with `guidance`.
"""
from __future__ import annotations

import secrets
import sys
import time
from collections import deque
from concurrent.futures import Future
from copy import copy
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.geometry import inv, transform
from realtime.mapping.backend import MapBackend
from realtime.mapping.global_grid import GlobalGrid
from realtime.mapping.no_go import Area, Fence, NoGo
from realtime.navigation.navigator import GlobalPlanner
from realtime.semantic_memory.objects import ObjectMap
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.sensors.types import CameraModel

from .config import CoreConfig
from .latency import LatencyRecorder
from .messages import Guidance, PoseHistory, Report, ScanPacket
from .map_files import read_index, write_index
from .path_model import PathModel
from .search import ObjectSearch, Semantics
from .stored import COLOR, StoredMap, load_maps


def at_once(f, *args) -> Future:
    """Like `Executor.submit`, but the caller waits."""
    out = Future()
    try:
        out.set_result(f(*args))
    except Exception as e:
        out.set_exception(e)
    return out


class MapServer:
    """The running map can always be used. `stored` holds the maps in which the robot has not been recognised yet.

    Every map has a frame with a name. The operator's coordinates refer to one of them, `home`: that of the map which was given
    at the start, or in which the run has begun. It is the frame of the running map or of one that is still in `stored`."""

    FARTHEST = 100.0                                  # distance of a goal or of a closed area outside of the map [m]; the planner needs a grid that reaches it

    def __init__(self, config: CoreConfig, backend: MapBackend | None = None, recorder: LatencyRecorder | None = None):
        self.cfg = config
        self.lat = recorder or LatencyRecorder()
        self.color = _core.ColorMap(self.cfg.color)
        self.backend = backend or MapBackend(self.cfg.backend)
        self.grid = GlobalGrid()
        self.planner = GlobalPlanner(self.cfg.navigator)
        self.poses = PoseHistory(30.0)                # of the IMU in the odometry frame, for images and late answers of models
        self.things = ObjectMap()                     # what the detector has seen, searchable by words
        self.no_go = NoGo()                           # what the operator has closed, see `forbid`
        self.semantics: Semantics | None = None       # only with a detector, see `look_with`
        self.search: ObjectSearch | None = None       # running or last task "go to the X"
        self.monitor = None                           # only after `watch_cameras`
        self.paths: PathModel | None = None           # only after `ask_for_paths`
        self.packet: ScanPacket | None = None         # newest scan
        self.report = Report(0.0)                     # newest news from the control half
        self.scan_count = 0                           # scans written into the map
        self.cleared_voxels = 0
        self.on_corrections = self.apply_corrections  # called with the result of every loop closure
        self._keyframe = self._checked = None
        self._keyframe_variance = 0.0
        self._last_color: dict[int, float] = {}
        self._images: dict[int, deque] = {}
        self.stored: list[StoredMap] = []
        self.frame = self.home = secrets.token_hex(8)
        self.submit = at_once                         # searches of a large map take seconds; a real process gives them to a thread
        self._turn, self._next_search = 0, -np.inf
        self._looking: tuple | None = None            # stored map, running map, begin and answer of the search
        self._unusable: list[StoredMap] = []

    # ---- input --------------------------------------------------------------------------------
    def on_packet(self, p: ScanPacket):
        """Writes one registered scan into the map. Returns the keyframe it has completed, if any."""
        if self.packet is not None and p.session != self.packet.session:
            self.new_session()                        # the odometry has started anew, or its process has
        self.packet = p
        self.poses.add(p.trajectory)
        if self.monitor is not None:
            self.monitor.on_scan(p)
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
                keyframe = self._add_patch(self.backend.add_scan(p.t, p.T_odom_imu, static, self._drift()))
        if self.semantics is not None:
            with self.lat.span("semantic_scan"):
                self.semantics.on_scan(p)
        if self.paths is not None:
            self.paths.ask(self)
        self._fuse_pending()
        return keyframe

    def _drift(self) -> float:
        """Position error since the last keyframe that the odometry knows it cannot see [m]."""
        return float(np.sqrt(max(0.0, self.packet.sigma ** 2 - self._keyframe_variance)))

    def _add_patch(self, keyframe):
        if keyframe is not None:
            p = self.packet
            self._keyframe, self._keyframe_variance = keyframe, p.sigma ** 2
            if p.trusted:                             # else the local map has drifted since the last scan of the keyframe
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
        """Keeps an image until a scan that covers its exposure has arrived, however late the scans are. `t`: stamp of the image."""
        if self.monitor is not None:
            cam = self.monitor.offer_image(camera_id, cam, image, t)
        if self.paths is not None and camera_id == 0:            # the one that looks where the robot goes
            self.paths.offer_image(self, cam, image, t)
        waiting = self._images.setdefault(camera_id, deque())
        if waiting and t < waiting[-1][2]:            # one of the two stamps is wrong
            waiting.clear()
        last = waiting[-1][2] if waiting else self._last_color.get(camera_id, -np.inf)
        if 0 <= t - last < self.cfg.color_period:
            return
        if len(waiting) == 8:                         # no scan for seconds
            self.lat.count("image_dropped")
            return
        waiting.append((cam, image, t, kw))
        self._fuse_pending()

    def _fuse_pending(self) -> None:
        if self.packet is None:
            return
        for k, waiting in self._images.items():
            ready = None
            while waiting and waiting[0][2] + waiting[0][0].time_offset <= self.packet.t:
                ready = waiting.popleft()
            if ready is not None:                     # after a pause only the newest one
                cam, image, t, kw = ready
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
        if self.semantics is not None and camera_id == 0:        # the search turns this one to where it wants to look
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
                self.planner.update(now, self.grid, p.local, p.T_odom_imu, self.backend.T_map_odom, self.T_map_body()[:2, 3], self.report,
                                    self.no_go.areas())
        return info

    def apply_corrections(self, corrections: list[np.ndarray]) -> None:
        self.color.reanchor(corrections)
        poses = [k.T_map_imu for k in self.backend.keyframes]
        self.grid.recompose(poses)
        self.things.reanchor(corrections)
        self.no_go.reanchor(corrections)
        if self.packet is not None:                   # the last correction belongs to the place where the robot is
            poses = poses + [self.backend.T_map_odom @ self.packet.T_odom_imu]
        before = np.array([(inv(c) @ T)[:2, 3] for c, T in zip(corrections, poses)])

        def shift(p):
            return corrections[int(np.argmin(np.linalg.norm(before - p[:2], axis=1)))]
        self.planner.follow(shift)
        for part in (self.semantics, self.search):
            if part is not None:
                part.move(shift)

    def cancel(self, now: float) -> None:
        """Drops the goal, and the search that may just be about to set one."""
        self.planner.cancel()
        if self.search is not None and not self.search.done:
            self.search.cancel(now)

    def watch_cameras(self, adopt: bool = False, files: dict[int, str] | None = None, **kw):
        """Checks the mounting and the clock of the cameras from now on, see `CameraMonitor`, which is returned. The caller either
        starts its thread or calls its `step`."""
        from .camera_monitor import CameraMonitor, MonitorConfig

        self.monitor = CameraMonitor(self.poses, MonitorConfig(adopt=adopt), files, self.lat, **kw)
        return self.monitor

    def ask_for_paths(self, model) -> None:
        """`model`: a `vision.worker.SlowModel` that runs a `vision.lingbot_local.PlannerModel`. It gets every picture of the first camera
        while there is a route."""
        self.paths = PathModel(model)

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

    # ---- closed areas -------------------------------------------------------------------------
    def forbid(self, name: str, points) -> None:
        """Closes a line (two points) or an area (its corners in order) of the running map until `allow` opens it, see `no_go.py`."""
        name, p = name.strip(), np.array(points, float)
        if self.packet is None:
            raise ValueError("no scan has arrived yet")
        if not 0 < len(name) <= 40:
            raise ValueError("the area needs a name of at most 40 characters")
        if any(a.name == name for a in self.no_go.areas()):
            raise ValueError(f"there is already an area {name!r}")
        if p.ndim != 2 or p.shape[1] != 2:
            raise ValueError("every point has an x and a y")
        if not 2 <= len(p) <= 100 or len(self.no_go.areas()) >= 200:       # one message has to hold them all
            raise ValueError("a line has two points and an area three or more, at most 100, and there are at most 200 of them")
        if not np.isfinite(p).all():
            raise ValueError("the coordinates have to be finite")
        area, T, c = Area(name, p), self.T_map_body(), self.cfg.safety
        if np.ptp(p, 0).max() < 0.05:
            raise ValueError("the area is too small: all points are in the same place")
        if area.tangled():
            raise ValueError("the sides cross each other, so the corners are not in order")
        if any(np.linalg.norm(q - T[:2, 3]) > self.FARTHEST and not self.grid.covers(q) for q in p):
            raise ValueError(f"the area is neither on the map nor within {self.FARTHEST:.0f} m, but far away")
        fence = Fence([area], np.eye(4))
        x, y = fence.points(T)[:, :2].T
        if fence.inside(T[:2, 3]) or ((x > -c.rear) & (x < c.front) & (np.abs(y) < c.side)).any():
            raise ValueError("the robot stands there, lead it away first")
        self.no_go.add(name, p, self._places())

    def allow(self, name: str) -> None:
        if not self.no_go.remove(name.strip()):
            raise ValueError(f"there is no area {name!r}")

    def _places(self) -> np.ndarray:
        return np.array([k.T_map_imu[:2, 3] for k in self.backend.keyframes]).reshape(-1, 2)

    @property
    def waiting_areas(self) -> list[str]:
        """Names of the areas in stored maps. They mean nothing before the robot is recognised there."""
        return [a.name for s in self.stored for a in s.no_go.areas()]

    # ---- sessions and storage -----------------------------------------------------------------
    def new_session(self) -> None:
        """The odometry has started anew. The map so far is put aside until the robot is recognised in it."""
        if self.packet is not None:
            self._add_patch(self.backend.close_keyframe(self.packet.t, self._drift()))
        if self.backend.keyframes:
            self.stored.append(StoredMap(self.color, self.backend, self.grid, self.things, self.no_go, self.frame))
        self._name_frame(secrets.token_hex(8))
        self.color, self.backend, self.grid, self.things, self.no_go = _core.ColorMap(self.cfg.color), MapBackend(self.cfg.backend), GlobalGrid(), ObjectMap(), NoGo()
        self.cancel(self.packet.t)
        self.poses.clear()
        self._images.clear()
        self.packet = self._keyframe = self._checked = None
        self._keyframe_variance = 0.0
        for s in self.stored:
            if self._looking is None or s is not self._looking[0]:        # another thread may be working with that one
                s.forget()
        if self.semantics is not None:
            self.semantics.clear()
        if self.monitor is not None:
            self.monitor.restart()

    def _name_frame(self, name: str) -> None:
        """The running map has got another frame."""
        self.frame = name
        if self.joined:                               # the map with the frame `home` is lost, so there is no other meaning
            self.home = name

    @property
    def joined(self) -> bool:
        """Whether the robot knows where it is in the frame that coordinates refer to."""
        return all(s.frame != self.home for s in self.stored)

    def _recognise(self, now: float) -> None:
        """Looks for the robot in the stored maps, one after the other."""
        if self._looking is None:
            c, maps = self.backend.recent_cloud(), [s for s in self.stored if s not in self._unusable]
            if now < self._next_search or c is None or not maps or not self.packet.trusted:
                return
            self._turn += 1
            s = maps[self._turn % len(maps)]
            self._looking = s, self.backend, now, self.submit(self._look, s, now, *c)
        s, running, began, answer = self._looking
        if not answer.done():
            return
        self._looking, self._next_search = None, max(began + 1.0, now + 2 * (now - began))
        try:
            T = answer.result()
        except Exception as e:                        # the work goes on without this map
            print(f"the map with the frame {s.frame} cannot be searched: {e!r}", file=sys.stderr, flush=True)
            self._unusable.append(s)
            return
        if running is not self.backend:
            s.forget()                                # meanwhile the odometry has started anew
        elif T is not None:
            with self.lat.span("join"):
                self.join(s, T @ inv(self.backend.T_map_odom))

    def _look(self, s: StoredMap, now: float, cloud: np.ndarray, T_odom_imu: np.ndarray) -> np.ndarray | None:
        with self.lat.span("recognise"):
            return s.look(now, cloud, T_odom_imu)

    def join(self, s: StoredMap, T: np.ndarray) -> None:
        """Makes one map of the running one and a stored one. `T`: pose of the running map in the stored one. The stored one is
        moved when the robot knows the frame of the coordinates already, else the running one, like after a loop closure."""
        known, I = self.joined, np.eye(4)
        self.stored.remove(s)
        if self.packet is not None:
            self._add_patch(self.backend.close_keyframe(self.packet.t, self._drift()))
        newest = len(self.backend.keyframes) - 1
        if not known:
            self.frame = s.frame
            self.on_corrections(self.backend.move(T))
        c = s.hand_over(inv(T) if known else I)
        n = self.backend.join(s.backend, hold=known)
        self.color.load(*(c[k] for k in COLOR[:-1]), c["owner"] + n)
        self.grid.join(s.grid, n, [k.T_map_imu for k in self.backend.keyframes])
        self.things.join(s.things, n)
        self.no_go.join(s.no_go, n)
        if self.semantics is not None:
            self.semantics.limit(newest)
        self.lat.count("recognised")

    def resume(self, g: Guidance, now: float) -> None:
        """Takes over from a mapping process that has died: same odometry, so its map frame and its task still hold."""
        same = [s for s in self.stored if s.frame == g.frame]        # its last autosave, or the map it had been started with
        if same:
            self.join(same[0], g.T_map_odom)
        else:
            self.backend.move(g.T_map_odom)
            self._name_frame(g.frame)
        self.no_go = NoGo()                           # the autosave may be older than the last change
        for a in g.no_go:
            self.no_go.add(a.name, a.points, self._places())
        self.planner.take_over(g.goal)
        if g.phrase and self.semantics is not None:
            self.find(g.phrase, now)

    def _as_stored(self) -> StoredMap:
        """The running map as if a keyframe had just been completed. What has been seen since the last one belongs to it."""
        b, g, p = self.backend.copy(), copy(self.grid), self.packet
        kf = None if p is None else b.close_keyframe(p.t, self._drift())
        if kf is not None and p.trusted:
            g.patches = g.patches | {kf.id: g.make_patch(kf.id, p.local, p.T_odom_imu)}
        return StoredMap(self.color, b, g, self.things, self.no_go, self.frame)

    def save(self, path: str | Path) -> None:
        self.storage(path)()

    def storage(self, path: str | Path, everything: bool = False):
        """Copies the map and returns a function that writes it to a directory, see `map_files.py`. Maps in which the robot has
        not been recognised yet are written beside it, or stay there; not those that are kept in another directory, except with
        `everything`, for a process that has to go on from here."""
        path = Path(path).resolve()
        ready = {m["name"] for m in read_index(path)["maps"]}
        waiting = [s for s in self.stored if everything or s.library in (None, path)]
        running, home = self._as_stored(), self.home
        first, later = running.writer(path), [(s.name, s.writer(path)) for s in waiting if s.name not in ready]
        entry = lambda s: {"name": s.name, "library": None if s.library in (None, path) else str(s.library)}

        def write() -> int:
            """Returns the number of maps in the directory."""
            path.mkdir(parents=True, exist_ok=True)
            first()                                   # the only one that would be lost if there is no time for the others
            ready = {m["name"] for m in read_index(path)["maps"]}
            write_index(path, home, [entry(running)] + [entry(s) for s in waiting if s.name in ready])
            for name, job in later:
                if name not in ready:
                    job()
            if later:
                write_index(path, home, [entry(s) for s in (running, *waiting)])
            return 1 + len(waiting)
        return write

    @classmethod
    def load(cls, config: CoreConfig, path: str | Path, recorder: LatencyRecorder | None = None, own: bool = False) -> "MapServer":
        """Starts with an empty map and the stored ones beside it, see `load_maps`."""
        m = cls(config, recorder=recorder)
        home, m.stored = load_maps(path, config.color, config.backend, own)
        m.home = home or m.home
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
                        0.0 if p is None else p.t, self.goal_sigma(), self.frame, "" if self.search is None or self.search.done else self.search.phrase,
                        self.no_go.areas())

    def goal_sigma(self) -> float:
        """Uncertainty of the goal relative to the robot [m]. A goal that was seen long ago is off by the drift since then."""
        g, frames = self.planner.goal, self.backend.keyframes
        if g is None or g.position is None or not frames or self.packet is None:
            return 0.0
        k = int(np.argmin([np.sum((f.T_map_imu[:2, 3] - np.asarray(g.position)[:2]) ** 2) for f in frames]))
        return float(np.sqrt(self.backend.relative_sigma()[k] ** 2 + max(0.0, self.packet.sigma ** 2 - self._keyframe_variance)))

    @property
    def nbytes(self) -> int:
        return sum(m.color.bytes + m.backend.bytes() + m.grid.nbytes for m in (self, *self.stored))
