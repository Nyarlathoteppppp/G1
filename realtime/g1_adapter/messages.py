"""Decoding and unit conversion of the robot's messages. No DDS import, everything works on bytes and arrays.

The adapter reads serialized samples (CDR) instead of the generated Python classes: unpacking a 440 kB point
cloud or 35 nested motor states into Python objects costs milliseconds per message.

Malformed input raises `BadMessage`; the caller counts it and drops the message.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

import numpy as np

GRAVITY = 9.80665
JOINTS = 29


class BadMessage(ValueError):
    pass


# ---- CDR ------------------------------------------------------------------------------------------
class Cdr:
    """Cursor over one XCDR1 sample, both byte orders. Alignment counts from the end of the 4-byte header."""

    def __init__(self, data: bytes):
        if len(data) < 4 or data[0] != 0 or data[1] not in (0, 1):
            raise BadMessage(f"unsupported encapsulation {bytes(data[:2]).hex()}")
        self.data, self.pos, self.order = data, 4, "<" if data[1] else ">"

    def get(self, code: str, n: int = 1):
        size = struct.calcsize("=" + code)
        self.pos += -(self.pos - 4) % size
        try:
            v = struct.unpack_from(f"{self.order}{n}{code}", self.data, self.pos)
        except struct.error as e:
            raise BadMessage("truncated sample") from e
        self.pos += size * n
        return v if n > 1 else v[0]

    def text(self) -> str:
        n = self.get("I")
        if self.pos + n > len(self.data):
            raise BadMessage("truncated string")
        s = self.data[self.pos:self.pos + max(0, n - 1)]
        self.pos += n
        return bytes(s).decode("utf-8", "replace")

    def bytes(self) -> memoryview:
        n = self.get("I")
        if self.pos + n > len(self.data):
            raise BadMessage(f"truncated sequence, {n} bytes announced, {len(self.data) - self.pos} present")
        self.pos += n
        return memoryview(self.data)[self.pos - n:self.pos]

    def stamp(self) -> tuple[float, str]:
        """std_msgs/Header. Double precision keeps 0.2 us at present-day epoch seconds."""
        sec, nsec = self.get("i"), self.get("I")
        if nsec >= 1_000_000_000:
            raise BadMessage(f"invalid nanoseconds {nsec}")
        return sec + nsec * 1e-9, self.text()


# ---- MID-360 point cloud ---------------------------------------------------------------------------
_KINDS = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


@dataclass
class CloudConfig:
    time_field: str = "time"
    time_scale: float = 1e-9            # factory driver: nanoseconds after the header stamp
    max_span: float = 0.25              # longest plausible scan [s]
    max_rate: float = 1e6               # points per second; the MID-360 measures 2e5
    min_range: float = 0.05             # rejects the (0, 0, 0) of missing returns
    max_range: float = 100.0


@dataclass
class Cloud:
    t0: float                           # header stamp, start of the scan, sensor clock
    t_end: float                        # time of the last point, sensor clock
    xyz: np.ndarray                     # (n, 3) float32 [m]
    rel_time: np.ndarray                # (n,) float32, seconds after t0
    total: int                          # points in the message
    dropped: int                        # missing returns, non-finite values, glued points, bad times
    frame_id: str = ""


def decode_cloud(data: bytes, cfg: CloudConfig = CloudConfig()) -> Cloud:
    c = Cdr(data)
    stamp, frame = c.stamp()
    height, width = c.get("I"), c.get("I")
    fields = {}
    for _ in range(min(c.get("I"), 64)):
        name = c.text()
        offset, kind, count = c.get("I"), c.get("B"), c.get("I")
        fields[name] = (offset, kind, count)
    big, step, row = c.get("B"), c.get("I"), c.get("I")
    payload = c.bytes()
    n = height * width
    if n == 0:
        raise BadMessage("empty cloud")
    if step == 0 or row < width * step or len(payload) != height * row:
        raise BadMessage(f"size mismatch: {height}x{width}, step {step}, row {row}, {len(payload)} bytes")
    used = [f for f in ("x", "y", "z", cfg.time_field, "tag") if f in fields]
    missing = {"x", "y", "z", cfg.time_field} - set(used)
    if missing:
        raise BadMessage(f"missing fields {sorted(missing)}, present {sorted(fields)}")
    formats = []
    for f in used:
        offset, kind, _ = fields[f]
        if kind not in _KINDS or offset + np.dtype(_KINDS[kind]).itemsize > step:
            raise BadMessage(f"field {f} has type {kind} at offset {offset}")
        formats.append((">" if big else "<") + _KINDS[kind])
    dtype = np.dtype({"names": used, "formats": formats, "offsets": [fields[f][0] for f in used], "itemsize": step})
    p = np.ndarray((height, width), dtype, payload, strides=(row, step)).reshape(-1)

    xyz = np.stack([p["x"], p["y"], p["z"]], 1).astype(np.float32)
    with np.errstate(invalid="ignore", over="ignore"):
        rel = p[cfg.time_field].astype(np.float64) * cfg.time_scale
        r2 = np.einsum("ij,ij->i", xyz, xyz)
        ok = (r2 > cfg.min_range**2) & (r2 < cfg.max_range**2)            # false for NaN and infinity
    if not ok.any():
        raise BadMessage("no valid point")
    in_time = (rel >= 0) & (rel <= cfg.max_span)
    # A wrong unit shifts all values, single damaged points only a few.
    if np.count_nonzero(ok & in_time) < 0.5 * np.count_nonzero(ok) or np.count_nonzero(ok & in_time) > max(100, cfg.max_rate * np.ptp(rel[ok & in_time])):
        raise BadMessage(f"point times {rel[ok].min():.3g}..{rel[ok].max():.3g} s do not fit a scan, check the unit")
    ok &= in_time
    if "tag" in used:                   # Livox driver layout only, the factory topic does not carry the tag
        ok &= (p["tag"] & 0x0F) == 0
        if not ok.any():
            raise BadMessage("no valid point")
    xyz, rel = xyz[ok], rel[ok]
    return Cloud(stamp, stamp + float(rel.max()), xyz, rel.astype(np.float32), n, n - len(xyz), frame)


# ---- MID-360 IMU -----------------------------------------------------------------------------------
def decode_imu(data: bytes, accel_scale: float = GRAVITY) -> tuple[float, np.ndarray, str]:
    """(stamp, (gyro xyz [rad/s], specific force xyz [m/s^2]), frame). The driver reports acceleration in g."""
    c = Cdr(data)
    stamp, frame = c.stamp()
    c.get("d", 4 + 9)                   # orientation is not provided by the sensor
    gyro = c.get("d", 3)
    c.get("d", 9)
    v = np.array(gyro + c.get("d", 3))
    c.get("d", 9)
    if not np.isfinite(v).all():
        raise BadMessage("non-finite inertial sample")
    if not v[3:].any():
        raise BadMessage("acceleration is exactly zero")
    v[3:] *= accel_scale
    if np.abs(v[:3]).max() > 40.0 or np.abs(v[3:]).max() > 200.0:
        raise BadMessage(f"implausible inertial sample {np.round(v, 1).tolist()}")
    return stamp, v, frame


# ---- low state -------------------------------------------------------------------------------------
_IMU_STATE = [("quat", "f4", 4), ("gyro", "f4", 3), ("accel", "f4", 3), ("rpy", "f4", 3), ("temperature", "i2", 1)]
_MOTOR = [("mode", "u1", 1), ("q", "f4", 1), ("dq", "f4", 1), ("ddq", "f4", 1), ("tau", "f4", 1), ("temperature", "i2", 2),
          ("vol", "f4", 1), ("sensor", "u4", 2), ("motorstate", "u4", 1), ("reserve", "u4", 4)]
_LOW_STATE = [("version", "u4", 2), ("mode_pr", "u1", 1), ("mode_machine", "u1", 1), ("tick", "u4", 1), ("imu", _IMU_STATE, 1),
              ("motor", _MOTOR, 35), ("remote", "u1", 40), ("reserve", "u4", 4), ("crc", "u4", 1)]


def _layout(spec: list, offset: int = 0, prefix: str = "") -> tuple[dict, int]:
    """Offsets of a struct without variable-length members. CDR aligns primitives only and never pads the
    end of a nested struct, so a C-style dtype would be wrong."""
    out = {}
    for name, kind, count in spec:
        if isinstance(kind, list):
            for i in range(count):
                sub, offset = _layout(kind, offset, f"{prefix}{name}{i if count > 1 else ''}.")
                out.update(sub)
        else:
            size = int(kind[1])
            offset += -offset % size
            out[prefix + name] = (offset, kind, count)
            offset += size * count
    return out, offset


_OFFSETS, LOW_STATE_SIZE = _layout(_LOW_STATE)
_MOTOR_STRIDE = _OFFSETS["motor2.q"][0] - _OFFSETS["motor1.q"][0]


@dataclass
class LowState:
    mode_machine: int
    tick: int                           # [ms]
    quat_xyzw: np.ndarray               # pelvis IMU
    gyro: np.ndarray
    accel: np.ndarray                   # [m/s^2], no stamp in the message
    q: np.ndarray                       # (29,) float32, official motor order
    motor_errors: list[int]             # indices with motorstate != 0
    motor_temperature: float            # hottest winding [deg C]
    remote: bytes


def decode_low_state(data: bytes) -> LowState:
    if len(data) < 4 or data[0] != 0 or data[1] not in (0, 1):
        raise BadMessage("unsupported encapsulation")
    if len(data) < 4 + LOW_STATE_SIZE:
        raise BadMessage(f"low state has {len(data)} bytes, expected {4 + LOW_STATE_SIZE}")
    order = "<" if data[1] else ">"

    def one(name):
        o, kind, n = _OFFSETS[name]
        v = np.frombuffer(data, order + kind, n, 4 + o)
        return v if n > 1 else v[0].item()

    def motors(name):
        o, kind, n = _OFFSETS["motor0." + name]
        return np.ndarray((35, n), order + kind, data, 4 + o, (_MOTOR_STRIDE, int(kind[1])))

    w, x, y, z = quat = one("imu.quat").astype(np.float64)
    gyro, accel, q = one("imu.gyro"), one("imu.accel"), motors("q")[:JOINTS, 0]
    if not (np.isfinite(quat).all() and np.isfinite(gyro).all() and np.isfinite(accel).all() and np.isfinite(q).all()):
        raise BadMessage("non-finite low state")
    if abs(np.linalg.norm(quat) - 1.0) > 0.1:
        raise BadMessage(f"quaternion norm {np.linalg.norm(quat):.3f}")
    return LowState(one("mode_machine"), one("tick"), np.array([x, y, z, w]), gyro.astype(np.float64), accel.astype(np.float64),
                    q.astype(np.float32), np.flatnonzero(motors("motorstate")[:JOINTS, 0]).tolist(),
                    float(motors("temperature")[:JOINTS, 1].max()), one("remote").tobytes())


@dataclass
class SportState:
    fsm_id: int
    fsm_mode: int
    task_id: int
    task_time: float


def decode_sport_state(data: bytes) -> SportState:
    """unitree_hg SportModeState_. The unitree_go type of the same topic name is much longer and is refused."""
    if len(data) != 4 + 16:
        raise BadMessage(f"sport state has {len(data)} bytes, expected 20; is it the unitree_go type?")
    c = Cdr(data)
    return SportState(c.get("I"), c.get("I"), c.get("I"), c.get("f"))


def decode_battery(data: bytes) -> float:
    """State of charge [%] from unitree_hg BmsState_."""
    off, _ = _layout([("version", "u1", 3), ("cell", "u2", 40), ("voltage", "u4", 3), ("current", "i4", 1), ("soc", "u1", 1)])
    i = 4 + off["soc"][0]
    if len(data) <= i or data[i] > 100:
        raise BadMessage("invalid battery state")
    return float(data[i])


# ---- remote control --------------------------------------------------------------------------------
BUTTONS = ("R1", "L1", "start", "select", "R2", "L2", "F1", "F2", "A", "B", "X", "Y", "up", "right", "down", "left")


@dataclass
class Remote:
    sticks: tuple[float, float, float, float]     # lx, ly, rx, ry in [-1, 1]
    buttons: frozenset

    @property
    def damp(self) -> bool:
        return "L2" in self.buttons and "B" in self.buttons


def decode_remote(raw: bytes) -> Remote | None:
    """None when the robot has no link to the remote: the 40 bytes are then all zero."""
    if len(raw) != 40:
        raise BadMessage(f"remote frame has {len(raw)} bytes")
    if not any(raw):
        return None
    keys, lx, rx, ry, _l2, ly = struct.unpack_from("<H5f", raw, 2)
    sticks = (lx, ly, rx, ry)
    if not all(abs(v) <= 1.5 for v in sticks):    # also false for NaN
        raise BadMessage("remote sticks out of range")
    return Remote(sticks, frozenset(b for i, b in enumerate(BUTTONS) if keys >> i & 1))


@dataclass
class RemoteMonitor:
    """Turns remote frames into the takeover and emergency-stop flags of `contract.RobotState`.

    Flags are held for a moment after the last activity. The robot state is a latest-only channel, without
    the hold a short press between two reads would be lost.
    """
    dead_zone: float = 0.1
    hold: float = 0.5
    last_valid: float | None = None
    _active: float = field(default=-np.inf)
    _estop: float = field(default=-np.inf)

    def update(self, now: float, raw: bytes, alive: bool = True) -> None:
        """`alive` is False for a repeated message: it proves no radio link, but a stop in it still counts."""
        r = decode_remote(raw)
        if r is None:
            return
        if alive:
            self.last_valid = now
        if r.buttons or max(map(abs, r.sticks)) > self.dead_zone:
            self._active = now
        if r.damp:
            self._estop = now

    def active(self, now: float) -> bool:
        return now - self._active <= self.hold

    def estop(self, now: float) -> bool:
        return now - self._estop <= self.hold


# ---- encoders for the mock robot and the tests -----------------------------------------------------
class CdrWriter:
    def __init__(self):
        self.out = bytearray(b"\0\1\0\0")

    def put(self, code: str, *v) -> "CdrWriter":
        self.out += b"\0" * (-(len(self.out) - 4) % struct.calcsize("=" + code))
        self.out += struct.pack(f"<{len(v)}{code}", *v)
        return self

    def text(self, s: str) -> "CdrWriter":
        b = s.encode() + b"\0"
        self.put("I", len(b))
        self.out += b
        return self

    def header(self, stamp: float, frame: str) -> "CdrWriter":
        ns = round(stamp * 1e9)
        return self.put("i", ns // 1_000_000_000).put("I", ns % 1_000_000_000).text(frame)

    def done(self) -> bytes:
        self.out += b"\0" * (-len(self.out) % 4)
        return bytes(self.out)


FACTORY_POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("ring", "<u2"), ("time", "<f4")])


def encode_cloud(stamp: float, points: np.ndarray, frame: str = "livox_frame") -> bytes:
    """`points` is a structured array, normally of type FACTORY_POINT."""
    kinds = {np.dtype(v): k for k, v in _KINDS.items()}
    w = CdrWriter().header(stamp, frame).put("I", 1, len(points), len(points.dtype.names))
    for name in points.dtype.names:
        dt, offset = points.dtype.fields[name][:2]
        w.text(name).put("I", offset).put("B", kinds[dt]).put("I", 1)
    w.put("B", 0).put("I", points.itemsize, points.nbytes, points.nbytes)
    w.out += points.tobytes()
    return w.put("B", 1).done()


def encode_imu(stamp: float, gyro, accel_g, frame: str = "livox_frame") -> bytes:
    w = CdrWriter().header(stamp, frame)
    return w.put("d", *([0.0] * 13), *gyro, *([0.0] * 9), *accel_g, *([0.0] * 9)).done()


def encode_remote(lx=0.0, ly=0.0, rx=0.0, ry=0.0, buttons=()) -> bytes:
    """The two header bytes are placeholders, the official code only tests for a non-zero frame."""
    keys = sum(1 << BUTTONS.index(b) for b in buttons)
    return struct.pack("<2BH5f16x", 0x55, 0x51, keys, lx, rx, ry, 0.0, ly)
