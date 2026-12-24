"""Watches whether the cameras still sit and stamp as their calibration says, while the robot walks.

The mapping loop hands over scans and images and goes on; a background thread feeds one `CameraTracker` per camera with them
(docs/realtime/calibration.md, section 4). Everything is in the odometry frame, because loop closures move the map frame, and
points of moving objects are left out.

By default this only watches: `status` tells how far a camera seems to be from the calibration in use, and one warning is
printed per incident. With `adopt` the estimate replaces the calibration for later images, see `MonitorConfig`.

A robot that stands or only walks straight ahead gives no information. The height of the camera cannot be observed on flat
ground, so it is neither estimated nor changed.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from itertools import count
from pathlib import Path

import cv2
import numpy as np

from realtime.calibration.online import CameraTracker, Health, OnlineConfig, OnlineStatus, TrackerConfig
from realtime.calibration.pairs import PairCalibrator, thin
from realtime.calibration.state import CameraCalibration
from realtime.geometry import inv, rotation_angle, yaw_of
from realtime.sensors.camera_file import load_camera, save_camera
from realtime.sensors.camera_utils import camera_motion, core_camera, scaled
from realtime.sensors.types import CameraModel

from .latency import LatencyRecorder
from .messages import PoseHistory, ScanPacket


@dataclass
class MonitorConfig:
    max_rotation: float = 0.0052     # a deviation beyond 0.3 degrees [rad] ...
    max_time: float = 0.005          # ... or beyond this [s] ...
    min_sigmas: float = 3.0          # ... that is this significant ...
    warn_after: float = 5.0          # ... is reported when it has lasted this long [s]
    patience: float = 20.0           # a tracker that finds no agreement between images and points starts anew after this long [s]
    adopt: bool = False              # use the estimate for later images: when it has converged, the robot stands still ...
    adopt_after: float = 30.0        # ... and the deviation has lasted this long [s]
    span: float = 1.0                # scans this long before and after an image make up its point cloud [s]
    leaf: float = 0.03               # of that cloud [m]
    max_width: int = 960             # larger images are scaled down [pixel]
    min_move: tuple = (0.03, 0.026)  # the camera has to move this much between two keyframes [m, rad]
    max_drift: float = 0.02          # images are only compared while the odometry has gained or lost no more uncertainty than this [m]


def make_tracker(cam: CameraModel, poses: PoseHistory, up: np.ndarray) -> CameraTracker:
    """`up`: vertical direction in the IMU frame."""
    x = CameraCalibration.of(cam)
    return CameraTracker(PairCalibrator(cam, poses), x, OnlineConfig(fixed=(0, 0, 0, *(x.T_imu_cam[:3, :3].T @ up), 0, 0)))


class _Watched:
    """One camera. The mapping loop fills `waiting` and `job`, the rest belongs to the thread."""

    def __init__(self, given: CameraModel, use: CameraModel | None = None, adopted: list | None = None):
        self.given = given                       # what the owner believes
        self.use = use or given                  # what the map uses for new images
        self.adopted = adopted or []
        self.waiting: deque = deque(maxlen=4)    # images whose later scans have not arrived
        self.job: tuple | None = None            # newest image with all its scans
        self.taken = -np.inf                     # stamp of the last image that was accepted
        self.gap = False                         # the odometry was not trusted for a moment
        self.replaced = 0
        self.tracker: CameraTracker | None = None
        self.up = np.zeros(3)
        self.begun = -np.inf                     # stamp of its first keyframe
        self.view: np.ndarray | None = None      # where the last keyframe was taken
        self.status: OnlineStatus | None = None
        self.t = -np.inf                         # stamp of the last keyframe
        self.found: str | None = None            # "moved": the deviation is beyond the limit, "lost": the images do not fit at all ...
        self.since = -np.inf                     # ... from here on
        self.warned = False
        self.changes: deque = deque(maxlen=10)   # stamps at which the camera seems to have moved
        self.keyframes, self.cpu, self.problem = 0, 0.0, None


def _size(d: np.ndarray, sigma: np.ndarray) -> tuple[float, float]:
    """Length of a vector and its standard deviation in that direction."""
    n = float(np.linalg.norm(d))
    return n, float(np.linalg.norm(sigma * (d / n if n > 1e-9 else 3 ** -0.5)))


class CameraMonitor:
    """`poses`: IMU in the odometry frame, at least `TrackerConfig.window` seconds of it. `files`: camera index -> file that its
    calibration came from; an adopted one is written next to it. Without `start` the owner calls `step`."""

    def __init__(self, poses: PoseHistory, config: MonitorConfig | None = None, files: dict[int, str] | None = None,
                 recorder: LatencyRecorder | None = None, tracker=make_tracker, say=lambda text: print(text, flush=True)):
        self.poses, self.cfg, self.files = poses, config or MonitorConfig(), files or {}
        self.lat, self._make, self._say = recorder or LatencyRecorder(), tracker, say
        self.period = TrackerConfig().period
        self._cameras: dict[int, _Watched] = {}
        self._scans: deque[ScanPacket] = deque()
        self._newest = -np.inf
        self._gap = -np.inf                          # stamp of the last scan whose pose does not go with the ones before
        self._variance = (np.inf, 0.0)               # least and largest of the odometry since then [m^2]
        self._cv = threading.Condition()
        self._stop = False
        self.thread: threading.Thread | None = None

    # ---- called by the mapping loop, never waits for the thread -------------------------------
    def on_scan(self, p: ScanPacket) -> None:
        """Call it after the poses of the packet have been added."""
        with self._cv:
            self._newest, v = p.t, p.sigma ** 2
            low, high = self._variance = min(v, self._variance[0]), max(v, self._variance[1])
            # Poses before and after a gap must not be compared. In a blank corridor nothing holds the pose along it, and when the
            # LiDAR sees an end again, it jumps back. `trusted` allows much more than what spoils a comparison of images.
            if not p.trusted or high - low > self.cfg.max_drift ** 2:
                self._gap, self._variance = p.t, (v, v)
                self._scans.clear()
                for c in self._cameras.values():
                    c.waiting.clear()
                    c.job, c.gap = None, True
                return
            self._scans.append(p)
            while self._scans[0].t < p.t - 2 * self.cfg.span - 0.3:
                self._scans.popleft()
            for c in self._cameras.values():
                while c.waiting and c.waiting[0][1] + self.cfg.span <= p.t:
                    c.replaced += c.job is not None
                    c.job = (*c.waiting.popleft(), list(self._scans))
                    self._cv.notify()

    def offer_image(self, k: int, cam: CameraModel, image: np.ndarray, t: float) -> CameraModel:
        """Returns the model to use for this image: `cam`, or what has been adopted since; another `cam` object begins anew. The
        image must not be changed afterwards."""
        with self._cv:
            c = self._cameras.get(k)
            if c is None or c.given is not cam:
                c = self._cameras[k] = _Watched(cam)
            if t > self._gap and t - c.taken >= self.period - 1e-6:
                c.taken = t
                c.waiting.append((image, t))
            return c.use

    def restart(self) -> None:
        """The odometry frame has changed: every estimate starts anew, what has been adopted stays in use."""
        with self._cv:
            self._scans.clear()
            self._cameras = {k: _Watched(c.given, c.use, c.adopted) for k, c in self._cameras.items()}

    def status(self) -> dict:
        return {str(k): self._describe(c) for k, c in list(self._cameras.items())}

    def _describe(self, c: _Watched) -> dict:
        s, now = c.status, self._newest
        out = {"name": c.use.name, "state": s.health.value if s is not None else "failed" if c.problem else Health.COLLECTING.value}
        if s is not None:
            d = s.calibration.minus(CameraCalibration.of(c.use))
            (rot, s_rot), (shift, s_shift) = _size(d[:3], s.sigma[:3]), _size(d[3:6], s.sigma[3:6])
            deviation, sigma = ({"deg": round(float(np.degrees(a)), 2), "cm": round(100 * b, 1), "ms": round(1e3 * float(x), 1)}
                                for a, b, x in ((rot, shift, d[6]), (s_rot, s_shift, s.sigma[6])))
            out |= {"deviation": deviation, "sigma": sigma, "finding": c.found, "for_s": round(c.t - c.since, 1) if c.found else None,
                    "warning": c.warned, "reasons": list(s.reasons), "age_s": round(now - c.t, 1)}
        return out | {"changes_s_ago": [round(now - t, 1) for t in list(c.changes)], "keyframes": c.keyframes, "replaced": c.replaced,
                      "cpu_s": round(c.cpu, 1), "adopted": list(c.adopted), "problem": c.problem}

    # ---- work ---------------------------------------------------------------------------------
    def start(self) -> "CameraMonitor":
        self.thread = threading.Thread(target=self._work, name="camera monitor", daemon=True)
        self.thread.start()
        return self

    def close(self, timeout: float = 2.0) -> None:
        with self._cv:
            self._stop = True
            self._cv.notify()
        if self.thread is not None:
            self.thread.join(timeout)

    def _work(self) -> None:
        """Keeps the priority of the mapping process, which is below the one of control. If it were lower, other programs would
        push it aside while it holds the interpreter lock, and the mapping loop would wait with it."""
        while not self._stop:
            if not self.step():
                with self._cv:
                    if not self._stop and all(c.job is None for c in self._cameras.values()):
                        self._cv.wait(0.5)

    def step(self) -> bool:
        """Works on one keyframe, if there is one."""
        with self._cv:
            cameras = dict(self._cameras)
            oldest = min(((c.job[1], k) for k, c in cameras.items() if c.job is not None), default=(None, None))[1]
            if oldest is not None:
                c = cameras[oldest]
                job, c.job, c.gap = (*c.job, c.gap), None, False
        for k, c in cameras.items():
            start = time.thread_time()
            try:
                if k == oldest:
                    with self.lat.span("camera_monitor"):
                        self._track(k, c, *job)
                if self.cfg.adopt and self._may_adopt(c):
                    self._adopt(k, c)
            except Exception as e:                   # whatever it is, the map goes on without the monitor
                if c.problem is None:
                    self._say(f"camera {k} ({c.use.name}) is not monitored: {type(e).__name__}: {e}")
                c.problem, c.tracker, c.status, c.found = f"{type(e).__name__}: {e}", None, None, None
            c.cpu += time.thread_time() - start
        return oldest is not None

    def _track(self, k: int, c: _Watched, image: np.ndarray, t: float, scans: list[ScanPacket], gap: bool) -> None:
        f = min(1.0, self.cfg.max_width / c.use.width)
        if c.tracker is None:
            up = np.mean([p.T_odom_imu[2, :3] for p in scans], 0)
            c.up, c.view, c.begun = up / np.linalg.norm(up), None, t
            c.tracker = self._make(scaled(c.use, f), self.poses, c.up)
        if gap:
            c.tracker.pairs.drop_before(np.inf)
        x = CameraCalibration.of(c.use) if c.status is None else c.status.calibration
        m = camera_motion(self.poses, x.apply(c.use), t + x.time_offset)
        if m is None:
            return
        if c.view is not None:
            D = inv(c.view) @ m[0]
            if np.linalg.norm(D[:3, 3]) < self.cfg.min_move[0] and rotation_angle(D[:3, :3]) < self.cfg.min_move[1]:
                return
        c.view = m[0]
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if f < 1:
            gray = cv2.resize(gray, (round(c.use.width * f), round(c.use.height * f)), interpolation=cv2.INTER_AREA)
        c.status, c.t = c.tracker.offer(gray, t, self._cloud(c.use, m[0], t, scans)), t
        c.keyframes += 1
        self._judge(k, c)

    def _cloud(self, cam: CameraModel, T_odom_cam: np.ndarray, t: float, scans: list[ScanPacket]) -> np.ndarray:
        """Points in the view of the camera and a little beside it, odometry frame."""
        wide, parts = core_camera(replace(cam, K=cam.K * [[0.85, 1, 1], [1, 0.85, 1], [1, 1, 1]])), []
        for p in scans:
            if abs(p.t - t) <= self.cfg.span:
                T = (inv(T_odom_cam) @ p.T_odom_imu).astype(np.float32)
                q = (np.delete(p.points, p.moving, 0) if len(p.moving) else p.points) @ T[:3, :3].T + T[:3, 3]
                parts.append(q[np.isfinite(wide.project(q)[:, 0])])
        q = np.concatenate(parts) if parts else np.zeros((0, 3), np.float32)
        q = thin(q, self.cfg.leaf) if len(q) else q
        return (q @ T_odom_cam[:3, :3].T + T_odom_cam[:3, 3]).astype(np.float32)

    def _judge(self, k: int, c: _Watched) -> None:
        s, cfg, tracker, found = c.status, self.cfg, c.tracker, None
        d = s.calibration.minus(CameraCalibration.of(c.use))
        rot, s_rot = _size(d[:3], s.sigma[:3])
        ease = 0.7 if c.found == "moved" else 1.0    # an estimate near the limit must not flicker
        if tracker.lost:
            found = "lost"
        elif tracker.settled and (rot > ease * max(cfg.max_rotation, cfg.min_sigmas * s_rot) or abs(d[6]) > ease * max(cfg.max_time, cfg.min_sigmas * s.sigma[6])):
            found = "moved"
        elif not tracker.settled or s_rot > cfg.max_rotation or s.sigma[6] > cfg.max_time:
            found = c.found                          # it has only just begun or knows too little, which takes nothing back
        if tracker.changes and tracker.changes[-1] == c.t or (found == "lost" and c.found != "lost"):
            c.changes.append(c.t)
        if found != c.found:
            c.found, c.since, c.warned = found, c.t, False
        if found and not c.warned and c.t - c.since >= cfg.warn_after:
            c.warned = True
            self._say(f"camera {k} ({c.use.name}): " + ("the images do not fit the LiDAR points at all (large knock, clock step, dirty lens, or the robot's own arms are in view)" if found == "lost" else
                      f"mounting or clock differ from the calibration in use by {np.degrees(rot):.1f} deg, {100 * np.linalg.norm(d[3:6]):.1f} cm, {1e3 * d[6]:+.0f} ms"))
        if tracker.lost and c.t - c.begun >= cfg.patience:
            c.tracker = None                         # it does not find back from there; the coarse images of a new start bear a larger error

    # ---- adoption -----------------------------------------------------------------------------
    def _may_adopt(self, c: _Watched) -> bool:
        return (c.found == "moved" and c.t - c.since >= self.cfg.adopt_after and c.status.health is Health.CONVERGED
                and self._newest - c.t < 5.0 and self._still())

    def _still(self) -> bool:
        """Compares the mean pose of the last second with the second before, because a robot that stands may sway."""
        T = [s[0] for u in np.arange(0, 2, 0.1) if (s := self.poses.state_at(self._newest - u)) is not None]
        if len(T) < 20:
            return False
        p, yaw = np.array([x[:3, 3] for x in T]), np.unwrap([yaw_of(x) for x in T])
        return bool(np.linalg.norm(p[:10].mean(0) - p[10:].mean(0)) < 0.03 and abs(yaw[:10].mean() - yaw[10:].mean()) < 0.035)

    def _adopt(self, k: int, c: _Watched) -> None:
        old, new = CameraCalibration.of(c.use), c.status.calibration
        T = new.T_imu_cam.copy()
        T[:3, 3] -= c.up * (c.up @ (T[:3, 3] - old.T_imu_cam[:3, 3]))        # the height keeps its value
        cam, d = replace(c.use, T_imu_cam=T, time_offset=new.time_offset), new.minus(old)
        change = f"{np.degrees(np.linalg.norm(d[:3])):.2f} deg, {100 * np.linalg.norm(T[:3, 3] - old.T_imu_cam[:3, 3]):.1f} cm, {1e3 * d[6]:+.1f} ms"
        with self._cv:
            if self._cameras.get(k) is not c:        # a new session has begun meanwhile
                return
            c.use, c.found, c.warned = cam, None, False
        file = None
        if k in self.files:
            try:
                file = str(self._store(Path(self.files[k]), cam, change))
            except Exception as e:
                c.problem = f"the adopted calibration could not be written: {type(e).__name__}: {e}"
        c.adopted.append({"t": round(c.t, 2), "change": change, "file": file})
        self._say(f"camera {k} ({cam.name}): calibration changed by {change}" + (f", written to {file}. The next run only uses it if it is given with --camera" if file else ""))

    @staticmethod
    def _store(original: Path, cam: CameraModel, change: str) -> Path:
        source = load_camera(original)[1]
        for n in count():
            path = original.with_name(f"{original.stem}_{time.strftime('%Y%m%d_%H%M%S')}{f'_{n}' if n else ''}{original.suffix}")
            try:
                path.open("x").close()               # the name is ours now, whatever was there before stays
                break
            except FileExistsError:
                pass
        try:
            save_camera(path, cam, source, f"adopted while running, {change} from {original.name}")
        except Exception:
            path.unlink()
            raise
        return path
