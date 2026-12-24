"""Channels between pipeline stages.

Two kinds of data flow through the system. Inertial and LiDAR data must be complete, so they use bounded
queues that report overflow. Everything a later stage could catch up with (images, maps, plans, model
outputs) uses latest-only slots: a slow consumer always gets the newest item and never builds up a backlog.
"""
from __future__ import annotations

import json
import mmap
import os
import struct
import threading
import time
from collections import deque

import numpy as np


def _make_fence():
    """Full memory barrier. x86 keeps stores in order by itself, the Jetson's ARM cores do not."""
    try:
        from realtime._core import fence

        return fence
    except ImportError:  # the adapter process may run in an environment without the compiled core
        pass
    try:
        import ctypes

        f = ctypes.CDLL("libatomic.so.1").atomic_thread_fence
        f.argtypes, f.restype = [ctypes.c_int], None
        return lambda: f(5)
    except (OSError, AttributeError):
        lock = threading.Lock()

        def pair():
            with lock:  # release followed by acquire
                pass
            with lock:
                pass

        return pair


_fence = _make_fence()


class _Segment:
    """Named shared memory. `multiprocessing.shared_memory` is avoided on purpose: before Python 3.13 every
    process that merely attaches also registers the segment for removal, so a viewer that exits would
    delete the channel under the running robot."""

    def __init__(self, name: str, size: int = 0, create: bool = False):
        self.path = "/dev/shm/" + name
        if create:
            self.unlink()
            fd = os.open(self.path, os.O_CREAT | os.O_EXCL | os.O_RDWR, 0o600)
            os.posix_fallocate(fd, 0, size)      # fails here when memory is short, not with a bus error while the robot walks
        else:
            fd = os.open(self.path, os.O_RDWR)
            size = os.fstat(fd).st_size
        try:
            self._map = mmap.mmap(fd, size)
        finally:
            os.close(fd)
        self.buf = memoryview(self._map)

    def close(self) -> None:
        self.buf.release()
        self._map.close()

    def unlink(self) -> None:
        try:
            os.unlink(self.path)
        except FileNotFoundError:
            pass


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

    def __init__(self, name: str, capacity: int = 0, create: bool = False):
        """`capacity` in bytes is chosen by the writer, readers take it from the segment."""
        overhead = self._BUF.size + self._META
        self._shm = _Segment(name, 64 + 3 * (overhead + capacity), create)   # new segments are zero-filled
        self._size = (len(self._shm.buf) - 64) // 3
        self.capacity, self.created = self._size - overhead, create
        if self.capacity < 0:                        # another process has created it but not sized it yet
            self._shm.close()
            raise ValueError(f"{name} is not ready")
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
        _fence()
        m = o + self._BUF.size
        b[m:m + len(meta)] = meta
        if a.nbytes:
            np.frombuffer(b, np.uint8, a.nbytes, m + self._META)[:] = a.reshape(-1).view(np.uint8)
        _fence()
        b[o:o + self._BUF.size] = self._BUF.pack(self._seq, self._seq, a.nbytes, len(meta), 0)
        _fence()
        b[:self._HEAD.size] = self._HEAD.pack(self._seq, self._seq, time.monotonic())
        return self._seq

    def read(self, only_new: bool = True) -> tuple[dict, np.ndarray] | None:
        """Newest complete item as (header, private copy), or None."""
        b = self._shm.buf
        for _ in range(8):
            seq = self._HEAD.unpack_from(b, 0)[0]
            if seq == 0 or (only_new and seq == self._read):
                return None
            _fence()
            o = 64 + (seq % 3) * self._size
            begin, end, nbytes, mlen, _r = self._BUF.unpack_from(b, o)
            if begin != seq or end != seq:
                continue
            _fence()
            m = o + self._BUF.size
            meta = bytes(b[m:m + mlen])
            data = np.frombuffer(b, np.uint8, nbytes, m + self._META).copy()
            _fence()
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

    def close(self, leave: bool = False) -> None:
        """`leave`: the last item stays readable for a process that takes over."""
        self._shm.close()
        if self.created and not leave:
            self._shm.unlink()


class SharedRing:
    """Broadcast ring in shared memory: one writer process, any number of readers, nothing is skipped
    unless a reader falls behind by the whole ring, which it detects and counts in `lost`.

    Used for inertial and LiDAR data. Each message is one array plus up to eight float64 header values.
    The writer never waits, so a stuck reader cannot stall the sensor process.
    """

    _HEAD = struct.Struct("<QQQd")               # written messages, slots, slot capacity, last write (monotonic)
    _SLOT = struct.Struct("<QQI8sIIII8d")        # begin, end, nbytes, dtype, ndim, shape[3], header values

    def __init__(self, name: str, slots: int = 0, capacity: int = 0, create: bool = False):
        self.created = create
        if create:
            self.slots, self.capacity = slots, capacity
            self._size = (self._SLOT.size + capacity + 63) // 64 * 64
            self._shm = _Segment(name, 64 + slots * self._size, True)
            self._shm.buf[:self._HEAD.size] = self._HEAD.pack(0, slots, capacity, 0.0)
        else:
            self._shm = _Segment(name)
            _, self.slots, self.capacity, _ = self._HEAD.unpack_from(self._shm.buf, 0)
            self._size = (self._SLOT.size + self.capacity + 63) // 64 * 64
        self._seq = 0
        self._next = self._HEAD.unpack_from(self._shm.buf, 0)[0]   # readers start with new data only
        self.lost = 0

    def write(self, array: np.ndarray, *header: float) -> int:
        a = np.ascontiguousarray(array)
        if a.nbytes > self.capacity or a.ndim > 3 or len(header) > 8:
            raise ValueError(f"message of {a.nbytes} bytes does not fit into a slot of {self.capacity}")
        self._seq += 1
        o, b = 64 + ((self._seq - 1) % self.slots) * self._size, self._shm.buf
        fields = (a.nbytes, a.dtype.str.encode(), a.ndim, *(a.shape + (1, 1, 1))[:3], *(tuple(header) + (0.0,) * 8)[:8])
        b[o:o + self._SLOT.size] = self._SLOT.pack(self._seq, 0, *fields)
        _fence()
        if a.nbytes:
            np.frombuffer(b, np.uint8, a.nbytes, o + self._SLOT.size)[:] = a.reshape(-1).view(np.uint8)
        _fence()
        b[o:o + self._SLOT.size] = self._SLOT.pack(self._seq, self._seq, *fields)
        _fence()
        b[:self._HEAD.size] = self._HEAD.pack(self._seq, self.slots, self.capacity, time.monotonic())
        return self._seq

    def read(self) -> tuple[tuple, np.ndarray] | None:
        """Oldest unread message as (header values, private copy), or None when there is nothing new."""
        b = self._shm.buf
        while True:
            newest = self._HEAD.unpack_from(b, 0)[0]
            if newest < self._next:          # the writer was restarted
                self._next = 0
            if newest == self._next:
                return None
            # Keep one slot of distance, the oldest one may be overwritten at any moment.
            oldest = max(0, newest - self.slots + 1)
            if self._next < oldest:
                self.lost += oldest - self._next
                self._next = oldest
            seq = self._next + 1
            _fence()
            o = 64 + ((seq - 1) % self.slots) * self._size
            begin, end, nbytes, dt, ndim, *rest = self._SLOT.unpack_from(b, o)
            _fence()
            data = np.frombuffer(b, np.uint8, nbytes, o + self._SLOT.size).copy() if begin == end == seq else None
            _fence()
            if data is None or self._SLOT.unpack_from(b, o)[:2] != (seq, seq):
                self.lost += 1               # overwritten while copying
                self._next = seq
                continue
            self._next = seq
            return tuple(rest[3:]), data.view(np.dtype(dt.rstrip(b"\0").decode())).reshape(rest[:ndim])

    def wait(self, timeout: float, poll: float = 0.0005) -> bool:
        """Sleeps until a message is available. Polling costs well under one percent of a core."""
        end = time.monotonic() + timeout
        while self._HEAD.unpack_from(self._shm.buf, 0)[0] == self._next:
            if time.monotonic() >= end:
                return False
            time.sleep(poll)
        return True

    def backlog(self) -> int:
        return max(0, self._HEAD.unpack_from(self._shm.buf, 0)[0] - self._next)

    def age(self) -> float:
        n, _, _, t = self._HEAD.unpack_from(self._shm.buf, 0)
        return time.monotonic() - t if n else float("inf")

    def close(self) -> None:
        self._shm.close()
        if self.created:
            self._shm.unlink()

