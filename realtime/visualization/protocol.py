"""Binary messages between LiveView and the browser. Little-endian, one message per WebSocket frame.

Header (16 bytes): magic 'G1', version u8, type u8, sequence u32, time f64 (clock of the core).
Array starts are 4-byte aligned, so the browser can view them without copying.
The viewer sends exactly one kind of message back: the u32 sequence number it has processed (flow control).
"""
from __future__ import annotations

import json
import struct
import zlib
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

MAGIC = b"G1"
VERSION = 1
HEADER = struct.Struct("<2sBBId")
POINT_BYTES = 10          # int16 xyz [mm from the block corner], uint8 rgb (sRGB), uint8 views (0 = never coloured)
BLOCK_BYTES = 16          # int32 block index xyz, uint32 number of points
NO_HEIGHT = -32768        # ground height that was never measured

_KEY_MASK, _KEY_OFFSET = np.uint64((1 << 21) - 1), 1 << 20
_SRGB = np.arange(4096, dtype=np.float64) / 4095
_SRGB = np.round(255 * np.where(_SRGB <= 0.0031308, 12.92 * _SRGB, 1.055 * np.power(_SRGB, 1 / 2.4) - 0.055)).astype(np.uint8)


class Type(IntEnum):
    HELLO = 1         # JSON: session, source, voxel, block size, host clock at the moment of sending
    BLOCKS = 2        # replaces whole map blocks
    DELETE = 3        # removes map blocks
    POSE = 4          # robot pose, velocity, pose age, host time of the update
    TRAJECTORY = 5    # complete trajectory in the map frame
    LOCAL_GRID = 6    # rolling local map: state and ground height
    GLOBAL_GRID = 7   # persistent navigation map: state only
    SCENE = 8         # paths, frontiers, goal, moving objects
    STATUS = 9        # JSON: mode, safety, latency, counters


@dataclass(slots=True)
class Block:
    """Encoded points of one map block."""
    n: int
    colored: int
    xyz: bytes        # int16 (n, 3)
    rgba: bytes       # uint8 (n, 4), last byte = views

    @property
    def nbytes(self) -> int:
        return BLOCK_BYTES + self.n * POINT_BYTES


def header(kind: Type, t: float) -> bytearray:
    """Header with sequence 0; `stamp` writes the number when the message is sent."""
    return bytearray(HEADER.pack(MAGIC, VERSION, kind, 0, t))


def stamp(message: bytearray, seq: int) -> bytearray:
    struct.pack_into("<I", message, 4, seq & 0xFFFFFFFF)
    return message


def parse_header(m: bytes) -> tuple[Type, int, float]:
    magic, version, kind, seq, t = HEADER.unpack_from(m)
    if magic != MAGIC or version != VERSION:
        raise ValueError("not a message of this protocol version")
    return Type(kind), seq, t


def _pad(b: bytearray) -> None:
    b.extend(bytes(-len(b) % 4))


# ---- map blocks -------------------------------------------------------------------------------
def unpack_keys(keys: np.ndarray) -> np.ndarray:
    """Block indices (N, 3) of the packed keys of ColorMap."""
    k = np.asarray(keys, np.uint64)
    return np.column_stack([(k >> np.uint64(42)) & _KEY_MASK, (k >> np.uint64(21)) & _KEY_MASK, k & _KEY_MASK]).astype(np.int32) - _KEY_OFFSET


def pack_key(index: np.ndarray) -> np.uint64:
    x, y, z = (int(v) + _KEY_OFFSET for v in index)
    return np.uint64(x << 42 | y << 21 | z)


def quantize(keys: np.ndarray, extracts: list[dict], block_size: float) -> list[Block]:
    """Encodes the dictionaries returned by ColorMap.extract_block."""
    count = np.array([len(e["views"]) for e in extracts])
    if not count.sum():
        return [Block(0, 0, b"", b"")] * len(extracts)
    corner = np.repeat(unpack_keys(keys) * block_size, count, axis=0)
    q = np.rint((np.concatenate([e["xyz"] for e in extracts]) - corner) * 1000).astype(np.int16)
    views = np.concatenate([e["views"] for e in extracts])
    c = np.empty((len(q), 4), np.uint8)
    c[:, :3] = _SRGB[(np.clip(np.concatenate([e["rgb"] for e in extracts]), 0, 1) * 4095).astype(np.int32)]
    c[:, 3] = np.minimum(views, 255)
    end = np.cumsum(count)
    seen = np.add.reduceat(np.append(views > 0, False).astype(np.int64), np.minimum(end - count, len(views))) * (count > 0)
    return [Block(int(n), int(s), q[b - n:b].tobytes(), c[b - n:b].tobytes()) for n, s, b in zip(count, seen, end)]


def encode_blocks(t: float, keys: list[int], blocks: list[Block]) -> bytearray:
    m = header(Type.BLOCKS, t)
    m += struct.pack("<I", len(keys))
    table = np.empty((len(keys), 4), "<i4")
    table[:, :3], table[:, 3] = unpack_keys(np.array(keys, np.uint64)), [b.n for b in blocks]
    m += table.tobytes()
    m += b"".join([b.xyz for b in blocks])
    _pad(m)
    m += b"".join([b.rgba for b in blocks])
    return m


def decode_blocks(m: bytes) -> dict[tuple, tuple[np.ndarray, np.ndarray]]:
    """{block index: (int16 millimetres, rgb + views)}"""
    n = struct.unpack_from("<I", m, 16)[0]
    table = np.frombuffer(m, "<i4", 4 * n, 20).reshape(-1, 4)
    a, total = 20 + 16 * n, int(table[:, 3].sum())
    xyz = np.frombuffer(m, "<i2", 3 * total, a).reshape(-1, 3)
    a += 6 * total
    rgba = np.frombuffer(m, np.uint8, 4 * total, a + (-a % 4)).reshape(-1, 4)
    end = np.cumsum(table[:, 3])
    return {tuple(int(v) for v in r[:3]): (xyz[e - r[3]:e], rgba[e - r[3]:e]) for r, e in zip(table, end)}


def encode_delete(t: float, keys: list[int]) -> bytearray:
    m = header(Type.DELETE, t)
    m += struct.pack("<I", len(keys))
    m += unpack_keys(np.array(keys, np.uint64)).astype("<i4").tobytes()
    return m


def decode_delete(m: bytes) -> list[tuple]:
    return [tuple(int(v) for v in r) for r in np.frombuffer(m, "<i4", offset=20).reshape(-1, 3)]


# ---- everything else --------------------------------------------------------------------------
def encode_json(kind: Type, t: float, data: dict) -> bytearray:
    return header(kind, t) + json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode()


def decode_json(m: bytes) -> dict:
    return json.loads(bytes(m[16:]))


def encode_pose(t: float, T_map_body: np.ndarray, velocity: np.ndarray, age: float, host: float) -> bytearray:
    """float32: x y z yaw, vx vy wz (body frame), age of the newest scan at the time of the update.
    float64: time.monotonic() of the update; the clock in the header may be simulated or recorded."""
    T = T_map_body
    v = [*T[:3, 3], np.arctan2(T[1, 0], T[0, 0]), *velocity, age]
    return header(Type.POSE, t) + np.asarray(v, "<f4").tobytes() + struct.pack("<d", host)


def encode_trajectory(t: float, xyz: np.ndarray) -> bytearray:
    return header(Type.TRAJECTORY, t) + np.asarray(xyz, "<f4").tobytes()


def encode_grid(kind: Type, t: float, state: np.ndarray, ground: np.ndarray | None, origin: np.ndarray, cell: float,
                T_map_grid: np.ndarray, base: float) -> bytearray:
    """Two float32/uint32 rows, then a zlib stream: uint8 state, and int16 ground height [mm above `base`] if present.

    `T_map_grid` places the grid axes in the map (planar part only). Unknown borders are cut off."""
    y, x = np.flatnonzero(state.any(1)), np.flatnonzero(state.any(0))
    y0, y1, x0, x1 = (y[0], y[-1] + 1, x[0], x[-1] + 1) if len(y) else (0, 0, 0, 0)
    s = np.ascontiguousarray(state[y0:y1, x0:x1])
    o = np.asarray(origin, float) + np.array([x0, y0]) * cell
    p = T_map_grid[:2, :2] @ o + T_map_grid[:2, 3]
    m = header(kind, t)
    m += struct.pack("<5f3I", p[0], p[1], np.arctan2(T_map_grid[1, 0], T_map_grid[0, 0]), cell, base, s.shape[1], s.shape[0], ground is not None)
    raw = s.tobytes()
    if ground is not None:
        g = ground[y0:y1, x0:x1] + T_map_grid[2, 3] - base
        ok = np.isfinite(g) & (s == 1)
        raw += np.where(ok, np.clip(np.nan_to_num(g, posinf=0, neginf=0) * 1000, -32000, 32000), NO_HEIGHT).astype("<i2").tobytes()
    m += zlib.compress(raw, 1)
    return m


def decode_grid(m: bytes) -> dict:
    x, y, yaw, cell, base, w, h, has_ground = struct.unpack_from("<5f3I", m, 16)
    raw = zlib.decompress(m[48:])
    out = {"origin": (x, y), "yaw": yaw, "cell": cell, "base": base, "state": np.frombuffer(raw, np.uint8, w * h).reshape(h, w)}
    if has_ground:
        out["ground"] = np.frombuffer(raw, "<i2", w * h, w * h).reshape(h, w)
    return out


def encode_scene(t: float, global_path: np.ndarray, local_path: np.ndarray, frontiers: np.ndarray, goal: np.ndarray, tracks: np.ndarray) -> bytearray:
    """Five float32 tables in the map frame, each preceded by its number of rows (u32).

    global_path, local_path, frontiers and goal: x y z. tracks: x y z vx vy radius height id."""
    m = header(Type.SCENE, t)
    for a, w in ((global_path, 3), (local_path, 3), (frontiers, 3), (goal, 3), (tracks, 8)):
        a = np.asarray(a, "<f4").reshape(-1, w)
        m += struct.pack("<I", len(a)) + a.tobytes()
    return m


def decode_scene(m: bytes) -> dict:
    out, a = {}, 16
    for name, w in (("global_path", 3), ("local_path", 3), ("frontiers", 3), ("goal", 3), ("tracks", 8)):
        n = struct.unpack_from("<I", m, a)[0]
        out[name] = np.frombuffer(m, "<f4", n * w, a + 4).reshape(n, w)
        a += 4 + 4 * n * w
    return out
