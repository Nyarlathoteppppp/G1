"""End-to-end latency accounting.

FPS says nothing about how old the information behind a command is. Every stage therefore records its own
duration, and every command records the age of the newest sensor data it is based on.
"""
from __future__ import annotations

import threading
import time
from contextlib import contextmanager

import numpy as np


class LatencyRecorder:
    def __init__(self, capacity: int = 20000):
        self._lock = threading.Lock()
        self._data: dict[str, list] = {}
        self._capacity = capacity
        self._events: dict[str, int] = {}

    def add(self, stage: str, milliseconds: float) -> None:
        with self._lock:
            d = self._data.setdefault(stage, [np.zeros(self._capacity, np.float32), 0, 0.0])
            d[0][d[1] % self._capacity] = milliseconds
            d[1] += 1
            d[2] = max(d[2], milliseconds)

    @contextmanager
    def span(self, stage: str):
        t = time.perf_counter()
        try:
            yield
        finally:
            self.add(stage, (time.perf_counter() - t) * 1e3)

    def count(self, event: str, n: int = 1) -> None:
        with self._lock:
            self._events[event] = self._events.get(event, 0) + n

    def events(self, event: str) -> int:
        return self._events.get(event, 0)

    def summary(self) -> dict:
        with self._lock:          # copies only: the control threads wait for this lock when they record
            data = {k: (buf[: min(n, self._capacity)].copy(), n, peak) for k, (buf, n, peak) in self._data.items()}
            events = dict(self._events)
        out = {}
        for k, (v, n, peak) in data.items():
            p = np.percentile(v, [50, 95, 99])
            out[k] = {"n": n, "p50": round(float(p[0]), 3), "p95": round(float(p[1]), 3), "p99": round(float(p[2]), 3), "max": round(float(peak), 3)}
        return {"stages_ms": out, "events": events}

    def table(self) -> str:
        s = self.summary()
        rows = [f"{'stage':<26}{'n':>7}{'p50':>9}{'p95':>9}{'p99':>9}{'max':>9}  ms"]
        rows += [f"{k:<26}{v['n']:>7}{v['p50']:>9.2f}{v['p95']:>9.2f}{v['p99']:>9.2f}{v['max']:>9.2f}" for k, v in s["stages_ms"].items()]
        rows += [f"{k:<26}{v:>7}" for k, v in s["events"].items()]
        return "\n".join(rows)
