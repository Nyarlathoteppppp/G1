"""Live cameras: RealSense through its SDK, anything else through V4L2.

Every frame needs the time at which the middle row was exposed; at 1.4 rad/s one millisecond is a pixel. The stamps
are made from the clock of the camera, which has no jitter, and mapped to `time.monotonic()` by the lower envelope of
the arrival times. The arrival itself is late by the exposure, the readout, the USB transfer and the scheduler, and by a
different amount in every frame. A constant error that remains is found by the calibration (`time_offset`).

Exposure is controlled here and not by the camera, because walking needs a hard limit on the exposure time that the
automatic mode of most cameras does not offer.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from statistics import median

import numpy as np

from realtime.synchronization.clock import ClockEstimator

from .types import CameraModel


@dataclass(slots=True)
class RawFrame:
    image: np.ndarray              # BGR, owned by the receiver
    arrival: float                 # host, time.monotonic()
    number: int = -1               # frame counter of the camera, -1: unknown
    stamp: float | None = None     # middle of the exposure of the first row, in the clock named by `clock` [s]
    clock: str = "arrival"         # device | host | arrival
    exposure: float = 0.0          # [s], 0: unknown
    gain: float = 0.0
    absolute: float | None = None  # the same instant as `stamp` in host time as the SDK sees it: unbiased, but not as smooth


class FrameClock:
    """Host time of the middle of the exposure of the middle row."""

    def __init__(self, fps: float, readout: float = 0.0, settle: int = 100):
        self.fps, self.readout, self.settle = fps, readout, settle
        self._device = ClockEstimator(window=30.0)
        self._counted = ClockEstimator(window=20.0, max_drift=0.02, jump=0.2)      # frame rates are only nominal
        self._late: list[float] = []
        self.source = "none"
        self.late = 0.0                 # how much later than the SDK the envelope puts a frame: the shortest transport

    def __call__(self, f: RawFrame) -> float:
        self.source = f.clock if f.stamp is not None else "arrival"
        if self.source == "arrival":
            t = self._counted.update(f.number / self.fps, f.arrival) if f.number >= 0 else f.arrival
            return t - 0.5 * (f.exposure + self.readout)
        t = f.stamp
        if self.source == "device":
            t = self._device.update(f.stamp, f.arrival)
            if f.absolute is not None and len(self._late) < self.settle:       # then it stays: a constant is what the calibration can find
                self._late.append(t - f.absolute)
                self.late = float(np.clip(median(self._late), 0.0, 0.1))
            t -= self.late
        return t + 0.5 * self.readout


class ExposureControl:
    """Exposure up to its limit first, then gain; the other way round when it is too bright. Small errors are left alone,
    because every change has to be compensated in the map."""

    def __init__(self, exposure: tuple[float, float] = (0.0002, 0.005), gain: tuple[float, float] = (16.0, 128.0), target: float = 0.42,
                 deadband: float = 0.15, period: float = 0.3):
        self.exposure_range, self.gain_range = tuple(map(float, exposure)), tuple(map(float, gain))
        self.target, self.deadband, self.period = target, deadband, period
        self.exposure, self.gain = self.exposure_range[1], self.gain_range[0]
        self._next = -np.inf
        self.level = None

    @property
    def fixed(self) -> bool:
        return self.exposure_range[0] == self.exposure_range[1] and self.gain_range[0] == self.gain_range[1]

    @staticmethod
    def measure(image: np.ndarray) -> float:
        """Mean brightness, 0..1. Clipped pixels count more than they show."""
        a = image[4::16, 4::16, 1]
        return float(np.where(a >= 250, 400.0, a).mean()) / 255.0

    def update(self, image: np.ndarray, now: float) -> bool:
        """Returns whether the camera needs new settings."""
        if self.fixed or now < self._next:
            return False
        self._next = now + self.period
        self.level = self.measure(image)
        ratio = self.target / max(self.level, 0.02)
        if abs(ratio - 1) < self.deadband:
            return False
        ratio = float(np.clip(ratio, 0.4, 2.5))          # images are gamma coded, so this undershoots and stays stable
        old = self.exposure, self.gain
        (e0, e1), (g0, g1) = self.exposure_range, self.gain_range
        if ratio > 1:
            self.exposure = min(old[0] * ratio, e1)
            self.gain = min(max(old[1], 1.0) * ratio * old[0] / self.exposure, g1) if self.exposure == e1 else old[1]
        else:
            self.gain = max(old[1] * ratio, g0)
            self.exposure = max(old[0] * ratio * max(old[1], 1.0) / max(self.gain, 1.0), e0) if self.gain == g0 else old[0]
        return (self.exposure, self.gain) != old


def fit_radtan(pixels: np.ndarray, rays: np.ndarray, K: np.ndarray) -> tuple[np.ndarray, float]:
    """Coefficients k1, k2, p1, p2, k3 that project `rays` (n, 3) onto `pixels` (n, 2), and the largest error [pixel].

    Cameras describe their distortion in several ways, some of them in the inverse direction. The rays come from the SDK, so
    this does not depend on its conventions."""
    x, y = (rays[:, :2] / rays[:, 2:]).T
    r2 = x * x + y * y
    f = np.array([K[0, 0], K[1, 1]])
    A = np.stack([np.r_[x * r2, y * r2], np.r_[x * r2**2, y * r2**2], np.r_[2 * x * y, r2 + 2 * y * y], np.r_[r2 + 2 * x * x, 2 * x * y],
                  np.r_[x * r2**3, y * r2**3]], 1)
    want = (pixels - [K[0, 2], K[1, 2]]) / f
    b = np.r_[want[:, 0] - x, want[:, 1] - y]
    weight = np.r_[np.full(len(x), f[0]), np.full(len(x), f[1])]
    D = np.linalg.lstsq(A * weight[:, None], b * weight, rcond=None)[0]
    e = ((A @ D - b) * weight).reshape(2, -1)
    return D, float(np.hypot(*e).max())


# ---- drivers ---------------------------------------------------------------------------------------------------
class _Stream:
    """One stream of a RealSense device. Frame metadata carry the clock of the camera. On a Jetson they need the kernel patches or
    the user-space (RSUSB) build of librealsense; without them only the arrival is known, and `FrameClock.source` says so."""

    def __init__(self, rs, sensor, profile, options: dict):
        self.rs, self.sensor, self.profile, self.fps = rs, sensor, profile.as_video_stream_profile(), float(profile.fps())
        for option, value in options.items():
            self.set(option, value)
        self._frames = rs.frame_queue(1)    # the newest frame only
        sensor.open(self.profile)
        sensor.start(self._frames)

    @staticmethod
    def find(rs, sensor, kind, form, size: tuple, fps: int):
        """The profile, or None if the camera does not offer it."""
        for p in sensor.get_stream_profiles():
            if (p.stream_type(), p.format(), p.fps()) == (kind, form, fps):
                v = p.as_video_stream_profile()
                if (v.width(), v.height()) == tuple(size):
                    return p
        return None

    def set(self, option, value: float) -> None:
        if self.sensor.supports(option) and not self.sensor.is_option_read_only(option):
            r = self.sensor.get_option_range(option)
            self.sensor.set_option(option, float(np.clip(r.min + round((value - r.min) / (r.step or 1)) * (r.step or 1), r.min, r.max)))

    @property
    def K(self) -> np.ndarray:
        i = self.profile.get_intrinsics()
        return np.array([[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]])

    def read(self, timeout: float) -> RawFrame | None:
        ok, frame = self._frames.try_wait_for_frame(int(timeout * 1e3))
        arrival = time.monotonic()
        if not ok:
            return None
        rs, V = self.rs, self.rs.frame_metadata_value
        meta = lambda key: frame.get_frame_metadata(key) if frame.supports_frame_metadata(key) else None
        middle, sent = meta(V.sensor_timestamp), meta(V.frame_timestamp)
        out = RawFrame(np.asanyarray(frame.get_data()).copy(), arrival, frame.get_frame_number(), gain=float(meta(V.gain_level) or 0))
        if middle is not None:
            # `sensor_timestamp` is the middle of the exposure and `frame_timestamp` its end. Their difference is in microseconds
            # for every sensor, which cannot be said of `actual_exposure`.
            out.stamp, out.clock = middle * 1e-6, "device"
            if sent is not None:
                out.exposure = 2e-6 * (sent - middle)
                if frame.get_frame_timestamp_domain() == rs.timestamp_domain.global_time:
                    out.absolute = frame.get_timestamp() * 1e-3 - (time.time() - time.monotonic()) - 1e-6 * (sent - middle)
        return out

    def close(self) -> None:
        for step in (self.sensor.stop, self.sensor.close):
            try:
                step()
            except RuntimeError:                 # already unplugged
                pass


class DepthStream(_Stream):
    """Depth pictures (uint16), seen from the left infrared lens; `T_cam_depth` places it in the frame of the colour lens."""

    EXPOSURE = 10_000                       # [us]; in a dark room the camera would expose for a whole picture period and smear what it sees while walking

    def __init__(self, rs, device, table: dict, colour):
        o, (size, fps) = rs.option, self.wanted(table)
        try:
            sensor = device.first_depth_sensor()
        except RuntimeError:
            sensor = None
        profile = sensor and self.find(rs, sensor, rs.stream.depth, rs.format.z16, size, fps)
        if not profile:
            raise OSError(f"no depth stream of {size[0]} x {size[1]} at {fps} Hz (a USB 2 cable offers fewer)")
        super().__init__(rs, sensor, profile, {o.emitter_enabled: 1, o.enable_auto_exposure: 1, o.auto_exposure_limit_toggle: 1, o.auto_exposure_limit: self.EXPOSURE,
                                               o.global_time_enabled: 1})
        self.scale = float(sensor.get_option(o.depth_units))
        x = profile.get_extrinsics_to(colour)
        self.T_cam_depth = np.eye(4)
        self.T_cam_depth[:3, :3], self.T_cam_depth[:3, 3] = np.reshape(x.rotation, (3, 3)).T, x.translation

    @staticmethod
    def wanted(table: dict) -> tuple[tuple, int]:
        return tuple(table.get("size", (848, 480))), int(table.get("fps", 15))


class RealSense:
    """Keys of `source`: serial, fps, white_balance; color = false leaves the colour stream closed; the table depth (size, fps) opens
    the depth stream as `depth`. One process has to serve both, because the user-space driver takes the whole device."""

    EXPOSURE_UNIT = 1e-4                    # the colour sensor counts exposure in 0.1 ms, the depth sensor would use 1 us

    def __init__(self, cam: CameraModel, source: dict, device=None):
        import pyrealsense2 as rs

        self.rs, serial = rs, str(source.get("serial", ""))
        if device is None:
            self._context = rs.context()
            found = {d.get_info(rs.camera_info.serial_number): d for d in self._context.query_devices()}
            if serial not in found and (serial or len(found) != 1):
                raise OSError(f"camera {serial or '(any)'} not found, connected: {sorted(found) or 'none'}" + ("; set source.serial" if len(found) > 1 else ""))
            device = found[serial] if serial else next(iter(found.values()))
        self.device, self.fps = device, float(source.get("fps", 30))
        sensor, o = device.first_color_sensor(), rs.option
        profile = _Stream.find(rs, sensor, rs.stream.color, rs.format.bgr8, (cam.width, cam.height), int(self.fps))
        if profile is None:
            raise OSError(f"no colour stream of {cam.width} x {cam.height} at {int(self.fps)} Hz (a USB 2 cable offers fewer)")
        self.profile, self.color, self.depth = profile.as_video_stream_profile(), None, None
        try:
            if "depth" in source:
                self.depth = DepthStream(rs, device, source["depth"], profile)
            if source.get("color", True):
                self.color = _Stream(rs, sensor, profile, {o.enable_auto_exposure: 0, o.auto_exposure_priority: 0, o.enable_auto_white_balance: 0,
                                                           o.white_balance: source.get("white_balance", 4500), o.global_time_enabled: 1})
        except (OSError, RuntimeError):
            self.close()
            raise

    def set_exposure(self, exposure: float, gain: float) -> None:
        if self.color is not None:
            self.color.set(self.rs.option.exposure, exposure / self.EXPOSURE_UNIT)
            self.color.set(self.rs.option.gain, gain)

    def intrinsics(self) -> tuple[np.ndarray, np.ndarray, float]:
        """K, D (radtan) of the factory calibration and the largest error of that conversion [pixel]."""
        i = self.profile.get_intrinsics()
        K = np.array([[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]])
        v, u = np.mgrid[0:i.height - 1:12j, 0:i.width - 1:16j]
        pixels = np.stack([u.ravel(), v.ravel()], 1)
        rays = np.array([self.rs.rs2_deproject_pixel_to_point(i, [float(a), float(b)], 1.0) for a, b in pixels])
        return K, *fit_radtan(pixels, rays, K)

    def offers_depth(self, table: dict) -> bool:
        try:
            size, fps = DepthStream.wanted(table)
            return _Stream.find(self.rs, self.device.first_depth_sensor(), self.rs.stream.depth, self.rs.format.z16, size, fps) is not None
        except RuntimeError:
            return False

    def read(self, timeout: float) -> RawFrame | None:
        return self.color.read(timeout)

    def close(self) -> None:
        for s in (self.color, self.depth):
            if s is not None:
                s.close()


class V4L2:
    """Any other camera under Linux. Keys of `source`: device ("/dev/video0" or a number), fps, fourcc, white_balance."""

    EXPOSURE_UNIT = 1e-4                        # V4L2_CID_EXPOSURE_ABSOLUTE

    def __init__(self, cam: CameraModel, source: dict, capture=None):
        import cv2

        self.cv2, device = cv2, source.get("device", 0)
        self.capture = c = capture or cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not c.isOpened():
            raise OSError(f"cannot open camera {device}")
        self.fps = float(source.get("fps", 30))
        for key, value in ((cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*source.get("fourcc", "MJPG"))), (cv2.CAP_PROP_FRAME_WIDTH, cam.width),
                           (cv2.CAP_PROP_FRAME_HEIGHT, cam.height), (cv2.CAP_PROP_FPS, self.fps), (cv2.CAP_PROP_BUFFERSIZE, 1),
                           (cv2.CAP_PROP_AUTO_EXPOSURE, 1), (cv2.CAP_PROP_AUTO_WB, 0), (cv2.CAP_PROP_WB_TEMPERATURE, source.get("white_balance", 4500))):
            c.set(key, value)
        size = int(c.get(cv2.CAP_PROP_FRAME_WIDTH)), int(c.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if size != (cam.width, cam.height):
            c.release()
            raise OSError(f"camera {device} delivers {size[0]} x {size[1]} instead of {cam.width} x {cam.height}")
        self._exposure = self._gain = 0.0

    def set_exposure(self, exposure: float, gain: float) -> None:
        self.capture.set(self.cv2.CAP_PROP_EXPOSURE, max(1, round(exposure / self.EXPOSURE_UNIT)))
        self.capture.set(self.cv2.CAP_PROP_GAIN, gain)
        self._exposure, self._gain = exposure, gain

    def read(self, timeout: float) -> RawFrame | None:
        if not self.capture.grab():              # OpenCV waits up to 10 s; a lost camera returns at once
            return None
        arrival = time.monotonic()
        ok, image = self.capture.retrieve()
        if not ok:
            return None
        out = RawFrame(image, arrival, exposure=self._exposure, gain=self._gain)
        t = self.capture.get(self.cv2.CAP_PROP_POS_MSEC) * 1e-3
        if 0 <= arrival - t < 0.5:               # CLOCK_MONOTONIC of the kernel when the first data of the frame came in: the first row is done
            out.stamp, out.clock = t - 0.5 * self._exposure, "host"
        return out

    def close(self) -> None:
        self.capture.release()


DRIVERS = {"realsense": RealSense, "v4l2": V4L2}


def open_camera(cam: CameraModel, source: dict):
    name = source.get("driver", "realsense")
    if name not in DRIVERS:
        raise ValueError(f"driver must be one of {sorted(DRIVERS)}, got {name!r}")
    return DRIVERS[name](cam, source)
