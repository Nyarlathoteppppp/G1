"""Finding 5, the loop of the mapping process on a virtual clock that only counts the CPU time of this process. Scans at 10 Hz through a ring of 24 slots, a camera at 15 Hz through a
latest-only slot, the detector answers after 0.5 s. The real `Mapping.step`, MapServer, Semantics and ObjectSearch. The grid is enlarged by its own `_grow`, nothing else changes."""
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.runtime import contract, processes
from realtime.runtime.messages import Report, ScanPacket
from realtime.runtime.processes import Mapping
from realtime.sensors.camera_file import named_camera
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task, found
from realtime.simulation.detector import word_vector


class Clock:
    def __init__(self, start):
        self.start, self.zero, self.idle, self.outside = start, time.process_time(), 0.0, 0.0

    def monotonic(self):
        return self.start + time.process_time() - self.zero - self.outside + self.idle

    perf_counter = staticmethod(time.perf_counter)


class Ring:
    """Packets of a robot that goes on standing where the walk has ended, with fresh stamps."""
    def __init__(self, clock, packet):
        self.clock, self.packet, self.next, self.lost, self.t0 = clock, packet, 0, 0, clock.monotonic()
        self.slots = contract.CAPACITY[contract.ODOM][0]
        self.age = []

    def read(self):
        written = int((self.clock.monotonic() - self.t0 - 0.05) * 10)       # 50 ms after the end of the scan
        if written - self.next > self.slots:
            self.lost += written - self.next - self.slots
            self.next = written - self.slots
        if written <= self.next:
            return None
        s = time.process_time()
        t = self.t0 + 0.1 * (self.next + 1)
        row = self.packet.trajectory[-1]
        track = np.repeat(row[None], 11, 0)
        track[:, 0] = np.linspace(t - 0.1, t, 11)
        buf = ScanPacket(**{**self.packet.__dict__, "t": t, "trajectory": track}).buffer()
        self.next += 1
        self.clock.outside += time.process_time() - s
        self.age.append(self.clock.monotonic() - t)
        return None, buf


class Camera:
    def __init__(self, clock, t0, shape):
        self.clock, self.t0, self.last, self.image = clock, t0, -1, np.full(shape, 90, np.uint8)

    def read(self):
        k = int((self.clock.monotonic() - self.t0 - 0.04) * 15)                 # 40 ms after the exposure
        if k <= self.last or k < 1:
            return None
        self.last = k
        return {"t": self.t0 + k / 15}, self.image


class Detector:
    def __init__(self, clock, latency):
        self.clock, self.latency, self.sent = clock, latency, None

    busy = property(lambda self: self.sent is not None)

    def submit(self, image, t, phrases):
        self.sent = (t, self.clock.monotonic(), list(phrases))
        return True

    def poll(self):
        if self.sent is None or self.clock.monotonic() < self.sent[1] + self.latency:
            return None
        (t, _, phrases), self.sent = self.sent, None
        return t, found(), {p: word_vector(p) for p in phrases}


@pytest.mark.parametrize("side", [0, 60, 70, 82, 95])
def test_loop(run, monkeypatch, side):
    for search in (True, False):
        k = Task(run, [])
        m = k.m
        if side:
            m.grid._grow(np.array([-side / 2, -side / 2]), np.array([side / 2, side / 2]))
        k.go(1.0)
        if not search:
            m.search = None
            m.semantics.eager = True
            m.planner.explore()
        clock = Clock(k.t)
        monkeypatch.setattr(processes, "time", clock)
        m.semantics.detector = det = Detector(clock, 0.5)
        m.semantics._waiting.clear()
        m.semantics._answer = m.semantics._last = None
        m.poses.clear()
        cam = named_camera("forward", (320, 240))
        ring = Ring(clock, m.packet)
        camera = Camera(clock, ring.t0, (240, 320, 3))
        m._last_color.clear(), m._images.clear()
        pictures0, answers0, lost0 = m.semantics.pictures, m.semantics.answers, m.semantics.lost
        me = SimpleNamespace(cfg=m.cfg, lat=m.lat, map=m, _left=None, odom=ring, report=SimpleNamespace(read=lambda: None), images={0: camera}, cameras={0: cam}, inbox=SimpleNamespace(poll=list),
                             guidance=SimpleNamespace(write=lambda b: None), _next_background=0.0, view=None, autosave=None)
        end = clock.monotonic() + 15.0
        while clock.monotonic() < end:
            g = m.planner.goal
            m.report = Report(clock.monotonic(), g.id if g else 0, "explore")
            if not Mapping.step(me):
                clock.idle += 0.003
        seconds = clock.monotonic() - clock.start
        print(f"\n{'with a search   ' if search else 'without a search'} grid {m.grid.state.shape[1] * 0.05:.0f} x {m.grid.state.shape[0] * 0.05:.0f} m, {seconds:.0f} s: {ring.next - ring.lost} scans read, {ring.lost} lost; age of a scan when it is read p50 {np.median(ring.age):.2f} s; "
              f"pictures to the detector {m.semantics.pictures - pictures0}, answers {m.semantics.answers - answers0}, useless {m.semantics.lost - lost0}, state {m.search.state.value if m.search else '-'}", flush=True, end="")
