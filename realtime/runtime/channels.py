"""Channels between pipeline stages.

Two kinds of data flow through the system. Inertial and LiDAR data must be complete, so they use bounded
queues that report overflow. Everything a later stage could catch up with (images, maps, plans, model
outputs) uses latest-only slots: a slow consumer always gets the newest item and never builds up a backlog.
"""
from __future__ import annotations

import json
import struct
import threading
import time
from collections import deque
from multiprocessing import shared_memory

import numpy as np


class LatestSlot:
    """In-process slot that holds only the newest item."""

    def __init__(self):
        self._cv = threading.Condition()
        self._item = None
        self._fresh = False
        self._closed = False
        self.put_count = self.taken_count = self.dropped = 0

    def put(self, item) -> None:
        with self._cv:
            self.dropped += self._fresh
            self._item, self._fresh = item, True
            self.put_count += 1
            self._cv.notify()

    def take(self, timeout: float | None = None):
        """Waits for a fresh item; returns None on timeout or after close()."""
        with self._cv:
            if not self._cv.wait_for(lambda: self._fresh or self._closed, timeout) or not self._fresh:
                return None
            self._fresh = False
            self.taken_count += 1
            return self._item

    def peek(self):
        with self._cv:
            return self._item

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._cv.notify_all()


class BoundedQueue:
    """FIFO for data that must not be skipped. Overflow drops the oldest item and is counted."""

    def __init__(self, capacity: int):
        self._cv = threading.Condition()
        self._q: deque = deque()
        self.capacity, self.overflow, self.high_water = capacity, 0, 0
        self._closed = False

    def put(self, item) -> None:
        with self._cv:
            if len(self._q) >= self.capacity:
                self._q.popleft()
                self.overflow += 1
            self._q.append(item)
            self.high_water = max(self.high_water, len(self._q))
            self._cv.notify()

    def take(self, timeout: float | None = None):
        with self._cv:
            if not self._cv.wait_for(lambda: self._q or self._closed, timeout) or not self._q:
                return None
            return self._q.popleft()

    def drain(self) -> list:
        with self._cv:
            out = list(self._q)
            self._q.clear()
            return out

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._cv.notify_all()

    def __len__(self) -> int:
        return len(self._q)


class SharedLatest:
    """Latest-only slot in shared memory for one writer process and any number of readers.

    The payload is a small JSON header plus one array buffer. Three buffers and a sequence number per
    buffer make the exchange lock-free: a writer never waits, a reader that was overtaken retries, and a
    crashed peer cannot block the other side.
    """

    _HEAD = struct.Struct("<QQd")      # newest sequence, writer heartbeat counter, heartbeat time (monotonic)
    _BUF = struct.Struct("<QQQII")     # begin sequence, end sequence, payload bytes, header bytes, reserved
    _META = 4096

    def __init__(self, name: str, capacity: int, create: bool = False):
        self._size = self._BUF.size + self._META + capacity
        self.capacity, self.created = capacity, create
        total = 64 + 3 * self._size
        if create:
            try:
                shared_memory.SharedMemory(name=name).unlink()
            except FileNotFoundError:
                pass
            self._shm = shared_memory.SharedMemory(name=name, create=True, size=total)
            self._shm.buf[:64] = bytes(64)
            for i in range(3):
                o = 64 + i * self._size
                self._shm.buf[o:o + self._BUF.size] = bytes(self._BUF.size)
        else:
            self._shm = shared_memory.SharedMemory(name=name, track=False) if _HAS_TRACK else shared_memory.SharedMemory(name=name)
        self._seq = 0
        self._read = 0
        self.skipped = 0

    def write(self, array: np.ndarray, **header) -> int:
        a = np.ascontiguousarray(array)
        meta = json.dumps({"dtype": a.dtype.str, "shape": a.shape, "wall": time.monotonic(), **header}).encode()
        if a.nbytes > self.capacity or len(meta) > self._META:
            raise ValueError(f"payload of {a.nbytes} bytes does not fit into {self.capacity}")
        self._seq += 1
        o, b = 64 + (self._seq % 3) * self._size, self._shm.buf
        b[o:o + self._BUF.size] = self._BUF.pack(self._seq, 0, a.nbytes, len(meta), 0)   # marks the buffer as being written
        m = o + self._BUF.size
        b[m:m + len(meta)] = meta
        if a.nbytes:
            np.frombuffer(b, np.uint8, a.nbytes, m + self._META)[:] = a.reshape(-1).view(np.uint8)
        b[o:o + self._BUF.size] = self._BUF.pack(self._seq, self._seq, a.nbytes, len(meta), 0)
        b[:self._HEAD.size] = self._HEAD.pack(self._seq, self._seq, time.monotonic())
        return self._seq

    def read(self, only_new: bool = True) -> tuple[dict, np.ndarray] | None:
        """Newest complete item as (header, private copy), or None."""
        b = self._shm.buf
        for _ in range(8):
            seq = self._HEAD.unpack_from(b, 0)[0]
            if seq == 0 or (only_new and seq == self._read):
                return None
            o = 64 + (seq % 3) * self._size
            begin, end, nbytes, mlen, _r = self._BUF.unpack_from(b, o)
            if begin != seq or end != seq:
                continue
            m = o + self._BUF.size
            meta = bytes(b[m:m + mlen])
            data = np.frombuffer(b, np.uint8, nbytes, m + self._META).copy()
            if self._BUF.unpack_from(b, o)[:2] != (seq, seq):
                continue  # overtaken while copying
            head = json.loads(meta)
            self.skipped += max(0, seq - self._read - 1) if self._read else 0
            self._read = seq
            return head, data.view(np.dtype(head.pop("dtype"))).reshape(head.pop("shape"))
        return None

    def age(self) -> float:
        """Seconds since the writer last published, inf when it never did."""
        seq, _, t = self._HEAD.unpack_from(self._shm.buf, 0)
        return time.monotonic() - t if seq else float("inf")

    def close(self) -> None:
        self._shm.close()
        if self.created:
            try:
                self._shm.unlink()
            except FileNotFoundError:
                pass


def _probe_track() -> bool:
    import inspect

    return "track" in inspect.signature(shared_memory.SharedMemory.__init__).parameters


_HAS_TRACK = _probe_track()
