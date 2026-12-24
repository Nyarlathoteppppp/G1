"""Maps a sensor clock to the host clock from (sensor stamp, arrival time) pairs.

Transport can only delay a message, never deliver it early, so the true offset is the lower envelope of
arrival - stamp. Averages would absorb the queueing delay; the envelope does not. The envelope is kept
as a lower convex hull over the last one to two windows, which also yields the drift between the two clocks.

A transport that has become slower for good must not end up in the offset: old data would look fresh. The offset is
therefore never above that of any earlier message plus the drift since then, which is at most `max_drift` and, once no message
has been that fast for a whole window, the last one seen. Only stamps that run backwards show that the sensor clock was set
back. Such a step is followed after at most two windows, and at once when five stamps are older than the newest one or when it
is longer than `jump`.
"""
from __future__ import annotations

from collections import deque


class ClockEstimator:
    def __init__(self, window: float = 30.0, min_transport: float = 0.0, max_drift: float = 6e-4, jump: float = 0.5):
        """`max_drift`: 1e-4 between two oscillators and 5e-4 while a network time daemon corrects the clock of the host."""
        self.window, self.min_transport, self.max_drift, self.jump = window, min_transport, max_drift, jump
        self._hull: deque[tuple[float, float]] = deque()
        self._young: deque[tuple[float, float]] = deque()        # the same over at most one window; takes over from the other one
        self._began = 0.0
        self._last = (0.0, 0.0)          # the last message
        self._ceiling = (0.0, 0.0)       # the offset is not above this, and when a message was the last to say so
        self._drift = 0.0                # at that time
        self._ref = None
        self._line = (0.0, 0.0)
        self._violations = 0
        self.samples = 0
        self.resets = 0

    def update(self, stamp: float, arrival: float) -> float:
        """Adds a pair and returns the stamp in host time."""
        if self._ref is None:
            self._ref = (stamp, arrival)
        x, y = stamp - self._ref[0], (arrival - self._ref[1]) - (stamp - self._ref[0])
        odd = self.samples > 0 and abs(y - self._value(x)) > self.jump
        if self.samples and not odd:
            (x0, y0), self._last = self._last, (x, y)
            if x < x0:
                self._ceiling = self._ceiling[0] + max(0.0, y - y0), self._ceiling[1]
        if odd or self.samples and x < self._hull[-1][0] - 1e-9:
            # A device restart or a time synchronisation step; one odd packet must not trigger it.
            self._violations += 1
            if self._violations < 5:
                return self.to_host(stamp)
            self._reset(stamp, arrival)
            x, y = 0.0, 0.0
        self._violations = 0
        self.samples += 1
        top, seen = self._ceiling
        if self._hull:
            top += (self.max_drift if x - seen < self.window else self._drift) * (x - self._hull[-1][0])
        self._ceiling = (top, seen) if y > top else (y, x)
        for h in (self._hull, self._young):
            while len(h) >= 2 and (h[-1][1] - h[-2][1]) * (x - h[-1][0]) >= (y - h[-1][1]) * (h[-1][0] - h[-2][0]):
                h.pop()
            h.append((x, y))
        if x - self._began > self.window:        # the hull no longer knows what a very low old point has hidden, the young one does
            self._hull, self._young, self._began = self._young, deque([(x, y)]), x
        while len(self._hull) > 2 and self._hull[1][0] < x - self.window:
            self._hull.popleft()
        self._fit(x)
        if y <= top:
            self._drift = self._line[1]
        elif self._value(x) > top:
            self._line = (top - self._line[1] * x, self._line[1])
        return self.to_host(stamp)

    def _reset(self, stamp: float, arrival: float) -> None:
        self._hull.clear(), self._young.clear()
        self._ref, self._began = (stamp, arrival), 0.0
        self._last = self._ceiling = self._line = (0.0, 0.0)
        self._drift = 0.0
        self.samples = 0
        self.resets += 1

    def _fit(self, x: float) -> None:
        h = self._hull
        if len(h) == 1:
            self._line = (h[0][1], 0.0)
            return
        # The supporting line below the centre of the window touches the hull edge that spans it.
        mid = 0.5 * (h[0][0] + x)
        for a, b in zip(h, list(h)[1:]):
            if b[0] >= mid:
                break
        span = x - h[0][0]
        slope = (b[1] - a[1]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        limit = self.max_drift if span > 5.0 else 0.0
        slope = min(max(slope, -limit), limit)
        self._line = (min(p[1] - slope * p[0] for p in h), slope)

    def _value(self, x: float) -> float:
        return self._line[0] + self._line[1] * x

    def to_host(self, stamp: float) -> float:
        if self._ref is None:
            return stamp
        x = stamp - self._ref[0]
        return self._ref[1] + x + self._value(x) - self.min_transport

    @property
    def drift_ppm(self) -> float:
        return self._line[1] * 1e6
