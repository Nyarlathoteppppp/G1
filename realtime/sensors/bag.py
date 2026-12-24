"""Replays ROS 1 bags and ROS 2 bags (sqlite3 or mcap) without a ROS installation.

Understands Livox CustomMsg and PointCloud2 clouds, Imu, JointState, Image and CompressedImage, and
yields the same message types as the live drivers. Large arrays are decoded with numpy directly from
the serialized bytes, so reading is much faster than real time.
"""
from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .types import LidarScan

STANDARD_GRAVITY = 9.80665
LIVOX_POINT = [("offset", "<u4"), ("xyz", "<f4", 3), ("intensity", "u1"), ("tag", "u1"), ("line", "u1")]
# PointField datatype -> numpy, from sensor_msgs/PointField.
FIELD_TYPES = {1: "i1", 2: "u1", 3: "<i2", 4: "<u2", 5: "<i4", 6: "<u4", 7: "<f4", 8: "<f8"}


@dataclass(slots=True)
class BagEvent:
    recorded: float      # when the recorder received the message [s]
    topic: str
    kind: str            # imu | scan | joints | image
    data: object


@dataclass(slots=True)
class JointSamples:
    t: float
    name: list
    position: np.ndarray
    velocity: np.ndarray
    effort: np.ndarray


def keep_livox(xyz: np.ndarray, tag: np.ndarray | None) -> np.ndarray:
    """Mask of usable returns. Points without return are reported as zeros. The low tag bits mark points glued
    between two surfaces and rain or dust; on MID-360 data they lie 4 to 6 times further off the surface."""
    ok = np.einsum("ij,ij->i", xyz, xyz) > 1e-4
    if tag is not None:
        ok &= (tag & 0x0F) == 0
    return ok


class _Cursor:
    """Reads the few scalars in front of the big arrays, for ROS 1 serialization and for CDR."""

    def __init__(self, raw, ros2: bool):
        self.b, self.ros2 = memoryview(raw), ros2
        self.base = 4 if ros2 else 0   # the CDR encapsulation header does not count for alignment
        self.i = self.base

    def scalar(self, fmt: str):
        d = np.dtype(fmt)
        if self.ros2:
            self.i = self.base + (self.i - self.base + d.itemsize - 1) // d.itemsize * d.itemsize
        v = np.frombuffer(self.b, d, 1, self.i)[0]
        self.i += d.itemsize
        return v

    def string(self) -> str:
        n = int(self.scalar("<u4"))
        s = bytes(self.b[self.i:self.i + n]).rstrip(b"\0").decode(errors="replace")
        self.i += n
        return s

    def header(self) -> float:
        if not self.ros2:
            self.scalar("<u4")  # sequence number
        sec, nsec = int(self.scalar("<i4")), int(self.scalar("<u4"))
        self.string()
        return sec + nsec * 1e-9


def parse_livox_custom(raw, ros2: bool) -> tuple[float, np.ndarray]:
    """Start time [s] and the structured point array of livox_ros_driver(2)/CustomMsg."""
    c = _Cursor(raw, ros2)
    c.header()
    timebase = int(c.scalar("<u8"))
    c.scalar("<u4")          # point_num, repeated as the array length below
    c.i += 4                 # lidar_id and three reserved bytes
    n = int(c.scalar("<u4"))
    # CDR pads each point to a multiple of four bytes, except after the last one.
    d = np.dtype({"names": [f[0] for f in LIVOX_POINT], "formats": [f[1] if len(f) == 2 else (f[1], f[2]) for f in LIVOX_POINT],
                  "offsets": [0, 4, 16, 17, 18], "itemsize": 20 if ros2 else 19})
    if ros2 and n and len(c.b) - c.i < n * 20:
        pad = np.frombuffer(bytes(c.b[c.i:]) + b"\0" * (n * 20 - (len(c.b) - c.i)), d, n)
        return timebase * 1e-9, pad
    return timebase * 1e-9, np.frombuffer(c.b, d, n, c.i)


def scan_from_points(t0: float, xyz: np.ndarray, rel: np.ndarray, intensity: np.ndarray | None, tag: np.ndarray | None) -> LidarScan | None:
    if not len(xyz):
        return None
    t_end = t0 + float(rel.max())
    ok = keep_livox(xyz, tag)
    return LidarScan(t0, t_end, np.ascontiguousarray(xyz[ok], np.float32), rel[ok].astype(np.float32),
                     None if intensity is None else intensity[ok])


def scan_from_cloud(msg) -> LidarScan | None:
    """PointCloud2 with x, y, z and a per-point time field. The time unit is recognised by its range."""
    names = [f.name for f in msg.fields]
    d = np.dtype({"names": names, "formats": [(FIELD_TYPES[f.datatype], f.count) if f.count > 1 else FIELD_TYPES[f.datatype] for f in msg.fields],
                  "offsets": [f.offset for f in msg.fields], "itemsize": msg.point_step})
    p = np.frombuffer(np.asarray(msg.data).tobytes(), d, msg.width * msg.height)
    if not len(p):
        return None
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    xyz = np.column_stack([p["x"], p["y"], p["z"]]).astype(np.float32)
    key = next((k for k in ("timestamp", "time", "t", "offset_time") if k in names), None)
    rel, t0 = np.zeros(len(p)), stamp
    if key is not None:
        v = p[key].astype(np.float64)
        span = v.max() - v.min()
        scale = 1e-9 if span > 1e5 else 1e-6 if span > 1e3 else 1e-3 if span > 2 else 1.0
        v *= scale
        t0 = float(v.min()) if v.min() > 1e8 else stamp + float(v.min())
        rel = v - v.min()
    return scan_from_points(t0, xyz, rel, p["intensity"].astype(np.float32) if "intensity" in names else None,
                            p["tag"].astype(np.uint8) if "tag" in names else None)


class BagReplay:
    """`topics` maps a topic to a kind; without it every topic with a known type is used.

    `accel_unit`: "g" or "m/s^2"; the default looks at the first second, because Livox drivers report g.
    """

    TYPES = {"sensor_msgs/msg/Imu": "imu", "sensor_msgs/msg/PointCloud2": "scan", "livox_ros_driver/msg/CustomMsg": "scan",
             "livox_ros_driver2/msg/CustomMsg": "scan", "livox_interfaces/msg/CustomMsg": "scan", "sensor_msgs/msg/JointState": "joints",
             "sensor_msgs/msg/Image": "image", "sensor_msgs/msg/CompressedImage": "image"}

    def __init__(self, path: str | Path, topics: dict[str, str] | None = None, accel_unit: str = "auto"):
        from rosbags.highlevel import AnyReader

        self.path = Path(path)
        self._open = lambda: AnyReader([self.path])
        self.topics, self.accel_unit = topics, accel_unit
        with self._open() as r:
            self.info = {c.topic: (c.msgtype, c.msgcount) for c in r.connections}
            self.duration = r.duration * 1e-9
            self.start = r.start_time * 1e-9
            if topics is None:
                self.topics = {c.topic: self.TYPES[c.msgtype] for c in r.connections if c.msgtype in self.TYPES}

    def _accel_scale(self, reader, topic: str) -> float:
        if self.accel_unit != "auto":
            return STANDARD_GRAVITY if self.accel_unit == "g" else 1.0
        n = []
        for c, _, raw in reader.messages([k for k in reader.connections if k.topic == topic]):
            a = reader.deserialize(raw, c.msgtype).linear_acceleration
            n.append((a.x * a.x + a.y * a.y + a.z * a.z) ** 0.5)
            if len(n) >= 200:
                break
        return STANDARD_GRAVITY if np.median(n) < 3.0 else 1.0

    def events(self, kinds: tuple = ("imu", "scan", "joints", "image"), start: float = 0.0, stop: float | None = None) -> Iterator[BagEvent]:
        """Messages in the order of recording. `start` and `stop` are seconds after the beginning of the bag."""
        with self._open() as r:
            want = [c for c in r.connections if self.topics.get(c.topic) in kinds]
            scale = {c.topic: self._accel_scale(r, c.topic) for c in want if self.topics[c.topic] == "imu"}
            lo = r.start_time + int(start * 1e9)
            hi = None if stop is None else r.start_time + int(stop * 1e9)
            for c, rec, raw in r.messages(want, start=lo, stop=hi):
                kind, data = self.topics[c.topic], None
                if kind == "imu":
                    m = r.deserialize(raw, c.msgtype)
                    w, a, s = m.angular_velocity, m.linear_acceleration, scale[c.topic]
                    data = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, w.x, w.y, w.z, a.x * s, a.y * s, a.z * s])
                elif kind == "scan" and c.msgtype.endswith("CustomMsg"):
                    t0, p = parse_livox_custom(raw, r.is2)
                    data = scan_from_points(t0, p["xyz"], p["offset"].astype(np.float64) * 1e-9, p["intensity"], p["tag"])
                elif kind == "scan":
                    data = scan_from_cloud(r.deserialize(raw, c.msgtype))
                elif kind == "joints":
                    m = r.deserialize(raw, c.msgtype)
                    data = JointSamples(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, list(m.name), np.asarray(m.position),
                                        np.asarray(m.velocity), np.asarray(m.effort))
                else:
                    data = decode_image(r.deserialize(raw, c.msgtype), c.msgtype)
                if data is not None:
                    yield BagEvent(rec * 1e-9, c.topic, kind, data)


def decode_image(m, msgtype: str) -> tuple[float, np.ndarray]:
    """(stamp, BGR image)."""
    import cv2

    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if msgtype.endswith("CompressedImage"):
        return t, cv2.imdecode(np.asarray(m.data, np.uint8), cv2.IMREAD_COLOR)
    a = np.asarray(m.data, np.uint8).reshape(m.height, m.step)[:, : m.width * (m.step // m.width)].reshape(m.height, m.width, -1)
    convert = {"rgb8": cv2.COLOR_RGB2BGR, "mono8": cv2.COLOR_GRAY2BGR, "bayer_rggb8": cv2.COLOR_BayerBG2BGR, "yuv422_yuy2": cv2.COLOR_YUV2BGR_YUY2,
               "rgba8": cv2.COLOR_RGBA2BGR, "bgra8": cv2.COLOR_BGRA2BGR}
    if m.encoding == "bgr8":
        return t, a
    if m.encoding not in convert:
        raise ValueError(f"unsupported image encoding {m.encoding}")
    return t, cv2.cvtColor(a, convert[m.encoding])
