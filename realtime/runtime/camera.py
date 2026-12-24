"""The camera process: takes frames from one camera, stamps them and keeps the newest one in shared memory.

It runs on its own, so a camera that hangs, is unplugged or needs seconds to start never delays localisation. The
mapping process simply finds no new image; the robot keeps walking on the LiDAR.

A depth camera is served in a second thread. Its pictures do not leave the process: they are reduced here to the points
that the control process puts into its local map.
"""
from __future__ import annotations

import sys
import threading
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.geometry import transform
from realtime.sensors.camera import ExposureControl, FrameClock, RawFrame, RealSense, open_camera
from realtime.sensors.camera_file import named_camera, save_camera
from realtime.sensors.types import CameraModel

from . import contract
from .latency import LatencyRecorder
from .links import Inbox


class CameraProcess:
    """Keys of `source` read here: publish (highest rate of published images [Hz]), exposure and gain (a number or [low, high]),
    color (false: there is no colour stream) and depth (there is one, see `RealSense`)."""

    LOST = 1.0                              # no frame for this long: open the camera again [s]

    def __init__(self, cam: CameraModel, source: dict, index: int = 0, prefix: str = contract.PREFIX, opener=open_camera):
        self.cam, self.source, self.index, self.prefix, self._opener = cam, source, index, prefix, opener
        self.lat = LatencyRecorder()
        self.slot = contract.slot(contract.IMAGE.format(index), True, 3 * cam.width * cam.height, prefix) if source.get("color", True) else None
        self.near = contract.slot(contract.NEAR, True, prefix=prefix) if "depth" in source else None
        self.inbox = Inbox(f"camera_{index}", prefix)
        pair = lambda v: tuple(v) if isinstance(v, (list, tuple)) else (v, v)
        self.control = ExposureControl(pair(source.get("exposure", (0.0002, 0.005))), pair(source.get("gain", (16.0, 128.0))))
        self.period = 1.0 / float(source.get("publish", 15.0))
        self.camera, self.clock, self.depth_clock = None, None, None
        self._depth, self._closing, self._depth_problem = None, threading.Event(), ""
        self._retry, self._due, self._seen = 0.5, 0.0, 0.0
        self._number, self._published = None, -1e9
        self.problem = "not opened yet"

    def _open(self, now: float) -> bool:
        if now < self._due:
            time.sleep(min(0.05, self._due - now))
            return False
        try:
            self.camera = self._opener(self.cam, self.source)
            self.camera.set_exposure(self.control.exposure, self.control.gain)
        except (OSError, RuntimeError) as e:            # RuntimeError: every failure inside librealsense
            self._fail(str(e))
            return False
        self.clock = FrameClock(self.camera.fps, self.cam.readout_time)
        self._seen, self._number, self.problem = time.monotonic(), None, ""
        if self.near is not None:
            self._closing.clear()
            self._depth_problem, self.depth_clock = "", FrameClock(self.camera.depth.fps)
            self._depth = threading.Thread(target=self._depth_pictures, args=(self.camera.depth,), daemon=True)
            self._depth.start()
        self.lat.count("opened")
        return True

    def _fail(self, why: str) -> None:
        if why != self.problem:
            print(f"camera {self.index}: {why}", file=sys.stderr, flush=True)
        self.problem = why
        self._shut()
        self._due, self._retry = time.monotonic() + self._retry, min(2 * self._retry, 5.0)

    def _shut(self) -> None:
        self._closing.set()
        if self._depth is not None:
            self._depth.join()
        if self.camera is not None:
            self.camera.close()
        self.camera = self._depth = None

    def _depth_pictures(self, stream) -> None:
        """Thread: every picture becomes points in the IMU frame, until the camera is closed or silent."""
        T, seen = self.cam.T_imu_cam @ stream.T_cam_depth, time.monotonic()
        try:
            while not self._closing.is_set():
                f = stream.read(0.2)
                if f is None:
                    if time.monotonic() - seen > self.LOST:
                        raise OSError("no depth pictures")
                    continue
                seen, t = f.arrival, self.depth_clock(f)
                points = _core.depth_points(f.image, stream.K, stream.scale)
                self.near.write(transform(T, points.astype(np.float64)).astype(np.float32), t=t, lens=T[:3, 3].tolist(), arrival=f.arrival, camera=self.cam.name)
                self.lat.add("depth_to_publish", (time.monotonic() - t) * 1e3)
        except Exception as e:                  # whatever it is, `step` opens the camera again
            self._depth_problem = str(e) or repr(e)

    def step(self) -> bool:
        """One frame at most. Returns whether an image was published."""
        for q in self.inbox.poll():
            self.inbox.reply(q, {"ok": True, **self.status()})
        if self.camera is None and not self._open(time.monotonic()):
            return False
        try:
            if self._depth_problem:
                raise OSError(self._depth_problem)
            if self.slot is None:
                self._closing.wait(0.02)
                return False
            f = self.camera.read(0.2)
            if f is None:
                if time.monotonic() - self._seen > self.LOST:
                    self._fail("no frames")
                return False
            return self._frame(f)
        except (OSError, RuntimeError) as e:
            self._fail(str(e))
            return False

    def _frame(self, f: RawFrame) -> bool:
        if f.image.shape != (self.cam.height, self.cam.width, 3):
            raise OSError(f"image of {f.image.shape} instead of {(self.cam.height, self.cam.width, 3)}")
        self.lat.add("frame_gap", (f.arrival - self._seen) * 1e3)
        self._seen, self._retry = f.arrival, 0.5
        if f.number >= 0 and self._number is not None and f.number > self._number + 1:
            self.lat.count("lost_frames", f.number - self._number - 1)
        self._number = f.number
        t = self.clock(f)
        if self.control.update(f.image, f.arrival):
            self.camera.set_exposure(self.control.exposure, self.control.gain)
        if t - self._published < 0.9 * self.period:
            return False
        self._published = t
        # The brightness is only comparable between frames while the gain stays, its scale differs between cameras.
        g = self.control.gain_range
        brightness = f.exposure / self.control.exposure_range[1] if g[0] == g[1] else 0.0
        self.slot.write(f.image, t=t, exposure=f.exposure, brightness=brightness, camera=self.cam.name, arrival=f.arrival)
        self.lat.add("exposure_to_publish", (time.monotonic() - t) * 1e3)
        return True

    def run(self, stop) -> None:
        while not stop.is_set():
            self.step()

    def status(self) -> dict:
        c, d = self.clock, self.depth_clock
        depth = {"depth": {"stamps": d.source if d else "none", "transport_ms": round(d.late * 1e3, 1) if d else None,
                           "image_age": None if np.isinf(self.near.age()) else round(self.near.age(), 3)}} if self.near else {}
        return {"camera": self.cam.name, "open": self.camera is not None, "problem": self.problem, "stamps": c.source if c else "none",
                "transport_ms": round(c.late * 1e3, 1) if c else None, "exposure_ms": round(self.control.exposure * 1e3, 2), "gain": round(self.control.gain, 1),
                "brightness": self.control.level, "image_age": round(self.slot.age(), 3) if self._published > 0 else None, **depth, **self.lat.summary()}

    def close(self) -> None:
        self._shut()
        for c in (self.slot, self.near, self.inbox):
            if c is not None:
                c.close()


def describe(path: str, serial: str = "", size: tuple = (1280, 720), fps: int = 30, mount: str = "forward", device=None) -> str:
    """Writes the file of a connected RealSense camera: lens from its factory calibration, pose from the drawing."""
    if Path(path).exists():
        raise SystemExit(f"{path} exists already; it may hold a calibration, so remove it yourself")
    source = {"driver": "realsense", "serial": serial, "fps": fps, "publish": 15.0, "exposure": [0.0002, 0.005], "gain": [16, 128], "white_balance": 4500}
    camera = RealSense(named_camera(mount, size), source, device)
    try:
        K, D, error = camera.intrinsics()
        info = lambda key: camera.device.get_info(key) if camera.device.supports(key) else "?"
        source["serial"] = info(camera.rs.camera_info.serial_number)
        table = {"size": [848, 480], "fps": 15}
        if mount == "factory" and camera.offers_depth(table):          # the one that looks down at the place before the feet
            source["depth"] = table
        about = f"{info(camera.rs.camera_info.name)}, USB {info(camera.rs.camera_info.usb_type_descriptor)}"
    finally:
        camera.close()
    save_camera(path, replace(named_camera(mount, size), K=K, D=D, model="radtan"), source,
                f"{about}. The lens data come from the factory calibration.\nThe pose is the drawing `{mount}`: measure it, then run the calibration of docs/realtime/calibration.md.")
    return f"{path}: {about}, distortion converted with an error of {error:.3f} pixel. The pose is only nominal."
