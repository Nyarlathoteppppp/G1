"""Records what crosses the shared memory, and plays it back.

A log is a directory of segments, each a sequence of records: 24 bytes (magic, channel, host time, size) and a payload
made by `messages.pack`. The reader stops at an incomplete record, so a log survives a power cut. With `keep` the
oldest segments are deleted, which makes the recorder a black box that can run all day.

Recordings contain images and point clouds of real places. They stay on the machine that made them.
"""
from __future__ import annotations

import json
import mmap
import struct
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

from . import contract
from .links import Link
from .messages import pack, unpack

_HEAD = struct.Struct("<IIdQ")
_MAGIC = 0x4731524C
RINGS = (contract.IMU, contract.SCAN, contract.ODOM)
SENSORS = (contract.IMU, contract.SCAN, contract.ROBOT, contract.NEAR, contract.IMAGE.format(0), contract.IMAGE.format(1))
DECISIONS = (contract.COMMAND, contract.ADAPTER, contract.REPORT, contract.GUIDANCE, contract.PREDICTION)


class Recorder:
    """Images are stored as JPEG. `ODOM` can be recomputed from the sensors and is by far the largest channel, so it is
    only recorded on request."""

    def __init__(self, path: str | Path, channels=SENSORS + DECISIONS, prefix: str = contract.PREFIX, segment_bytes: int = 1 << 29, keep: int = 0, quality: int = 92):
        self.path = Path(path)
        self.path.mkdir(parents=True, exist_ok=True)
        if any(self.path.glob("*.g1log")):
            raise FileExistsError(f"{self.path} already holds a recording")
        self.channels = list(channels)
        self.links = [Link(c, "ring" if c in RINGS else "slot", prefix) for c in self.channels]
        self.segment_bytes, self.keep, self.quality = segment_bytes, keep, quality
        self.counts: dict[str, int] = defaultdict(int)
        self.bytes, self._segment, self._file, self._size = 0, 0, None, 0

    def _write(self, k: int, payload: np.ndarray) -> None:
        if self._file is None or self._size >= self.segment_bytes:
            self._next()
        self._file.write(_HEAD.pack(_MAGIC, k, time.monotonic(), payload.nbytes))
        self._file.write(payload.data)
        self._size += _HEAD.size + payload.nbytes
        self.bytes += _HEAD.size + payload.nbytes
        self.counts[self.channels[k]] += 1

    def _next(self) -> None:
        if self._file is not None:
            self._file.close()
        self._file, self._size = open(self.path / f"{self._segment:05d}.g1log", "wb", buffering=1 << 20), 0
        self._segment += 1
        head = np.frombuffer(json.dumps({"channels": self.channels, "version": 1, "utc": time.time(), "monotonic": time.monotonic()}).encode(), np.uint8)
        self._file.write(_HEAD.pack(_MAGIC, 0xFFFFFFFF, time.monotonic(), head.nbytes) + head.tobytes())
        if self.keep:
            for old in sorted(self.path.glob("*.g1log"))[:-self.keep]:
                old.unlink()

    def step(self) -> bool:
        busy = False
        for k, link in enumerate(self.links):
            while (m := link.read()) is not None:
                busy = True
                head, a = m
                if self.channels[k].startswith("image"):
                    import cv2

                    ok, jpeg = cv2.imencode(".jpg", a, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                    head, a = {**head, "jpeg": True}, jpeg.reshape(-1)
                self._write(k, pack({"h": head}, {"a": np.asarray(a)}))
        return busy

    def run(self, stop) -> None:
        flushed = time.monotonic()
        while not stop.is_set():
            if not self.step():
                stop.wait(0.002)
            if time.monotonic() - flushed > 1.0 and self._file is not None:
                self._file.flush()
                flushed = time.monotonic()

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
        for link in self.links:
            link.close()


def read(path: str | Path, channels=None):
    """Yields (host time of recording, channel, header, array). Arrays are copies, images are decoded."""
    path = Path(path)
    for f in sorted(path.glob("*.g1log")) if path.is_dir() else [path]:
        if f.stat().st_size < _HEAD.size:
            continue
        with open(f, "rb") as h, mmap.mmap(h.fileno(), 0, access=mmap.ACCESS_READ) as m:
            at, names = 0, []
            while at + _HEAD.size <= len(m):
                magic, k, t, n = _HEAD.unpack_from(m, at)
                at += _HEAD.size
                if magic != _MAGIC or at + n > len(m):
                    break
                body, at = m[at:at + n], at + n
                if k == 0xFFFFFFFF:
                    names = json.loads(body)["channels"]
                    continue
                if channels is not None and names[k] not in channels:
                    continue
                meta, arrays = unpack(np.frombuffer(body, np.uint8))
                head, a = meta["h"], arrays["a"]
                if isinstance(head, dict) and head.pop("jpeg", False):
                    import cv2

                    a = cv2.imdecode(a, cv2.IMREAD_COLOR)
                yield t, names[k], head, a


def info(path: str | Path) -> dict:
    """Rates, gaps and delays per channel: the first thing to look at after recording on a new robot."""
    t, size, delay, extra = defaultdict(list), defaultdict(int), defaultdict(list), {}
    for at, name, h, a in read(path):
        t[name].append(at)
        size[name] += a.nbytes
        if name == contract.IMU:
            delay[name].append(at - a[-1, 0])
            extra.setdefault(name, []).extend(a[:, 0].tolist())
        elif name == contract.SCAN:
            delay[name].append(at - h[1])
            extra.setdefault(name, []).append((h[1] - h[0], len(a)))
        elif isinstance(h, dict) and "t" in h:
            delay[name].append(at - h["t"])
    out = {}
    for name, ts in t.items():
        ts = np.array(ts)
        d = {"messages": len(ts), "rate_hz": round((len(ts) - 1) / max(ts[-1] - ts[0], 1e-9), 2), "longest_gap_ms": round(float(np.diff(ts).max() * 1e3), 1) if len(ts) > 1 else None,
             "raw_mb": round(size[name] / 1e6, 1)}
        if delay[name]:
            d["delay_ms_p50_p95_max"] = [round(float(v) * 1e3, 2) for v in np.percentile(delay[name], [50, 95, 100])]
        if name == contract.IMU:
            s = np.diff(extra[name])
            d.update(sample_rate_hz=round(1 / float(np.median(s)), 1), largest_sample_gap_ms=round(float(s.max() * 1e3), 1), stamps_go_back=int((s <= 0).sum()))
        elif name == contract.SCAN:
            e = np.array(extra[name])
            d.update(scan_ms_p50=round(float(np.median(e[:, 0]) * 1e3), 1), points_p5_p50=np.percentile(e[:, 1], [5, 50]).astype(int).tolist())
        out[name] = d
    return out


class Player:
    """Writes the recorded sensors into the shared memory at the recorded pace, with the stamps moved to the present."""

    def __init__(self, path: str | Path, prefix: str):
        if prefix == contract.PREFIX:
            raise ValueError("a recording must not be played on the channels of the real robot")
        self.path, self.prefix = path, prefix
        self.out: dict = {}

    def _channel(self, name: str, nbytes: int):
        c = self.out.get(name)
        if c is None:
            c = self.out[name] = contract.ring(name, True, self.prefix) if name in RINGS else contract.slot(name, True, max(4096, nbytes), self.prefix)
        return c

    def run(self, stop, sensors=SENSORS) -> int:
        shift, n = None, 0
        for name in RINGS:                       # before the first message, because readers of a ring see only what comes later
            if name in sensors:
                self._channel(name, 0)
        for t, name, h, a in read(self.path, sensors):
            if shift is None:
                shift = time.monotonic() + 0.5 - t
            wait = t + shift - time.monotonic()
            if wait > 0 and stop.wait(wait) or stop.is_set():
                break
            c = self._channel(name, a.nbytes)
            if name == contract.IMU:
                a = a.copy()
                a[:, 0] += shift
                c.write(a, h[0] + shift)
            elif name == contract.SCAN:
                c.write(a, h[0] + shift, h[1] + shift, h[2] + shift)
            else:
                c.write(a, **{k: v + shift if k in ("t", "remote_t", "arrival") and v is not None else v for k, v in h.items()})
            n += 1
        return n

    def close(self) -> None:
        for c in self.out.values():
            c.close()
