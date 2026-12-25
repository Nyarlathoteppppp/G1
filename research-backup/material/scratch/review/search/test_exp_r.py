"""The real `Mapping.step` with a running search, on a virtual clock that advances with the CPU time the process uses (so other users of the machine do not count).
Scans arrive at 10 Hz of that clock through a stand-in for the ring of 24 slots. Only the extent of the grid differs."""
import time
from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.runtime import contract, processes
from realtime.runtime.messages import Report, ScanPacket
from realtime.runtime.processes import Mapping
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task


class Clock:
    def __init__(self, start):
        self.start, self.zero, self.idle, self.outside = start, time.process_time(), 0.0, 0.0

    def monotonic(self):
        return self.start + time.process_time() - self.zero - self.outside + self.idle


class Ring:
    def __init__(self, clock, packet):
        self.clock, self.packet, self.next, self.lost, self.t0 = clock, packet, 0, 0, clock.monotonic()
        self.slots = contract.CAPACITY[contract.ODOM][0]

    def read(self):
        written = int((self.clock.monotonic() - self.t0) * 10)
        if written - self.next > self.slots:
            self.lost += written - self.next - self.slots
            self.next = written - self.slots
        if written <= self.next:
            return None
        s = time.process_time()
        t = self.t0 + 0.1 * (self.next + 1)
        buf = ScanPacket(**{**self.packet.__dict__, "t": t}).buffer()
        self.next += 1
        self.clock.outside += time.process_time() - s          # writing is the work of the other process
        return None, buf


@pytest.mark.parametrize("search", [True, False])
def test_loop(run, monkeypatch, search):
    print()
    for side in (0, 70, 90, 110):
        k = Task(run, [])
        m = k.m
        if side:
            m.grid._grow(np.array([-side / 2, -side / 2]), np.array([side / 2, side / 2]))
        k.go(1.0)
        if not search:
            m.search = None
            m.planner.explore()
        clock = Clock(k.t)
        monkeypatch.setattr(processes, "time", clock)
        ring, wrote = Ring(clock, m.packet), []
        steps = []
        if m.search is not None:
            inner = m.search.step

            def timed(now, inner=inner):
                s = time.process_time()
                inner(now)
                steps.append(time.process_time() - s)
            m.search.step = timed
        me = SimpleNamespace(cfg=m.cfg, lat=m.lat, map=m, _left=None, odom=ring, report=SimpleNamespace(read=lambda: None), images={}, inbox=SimpleNamespace(poll=list),
                             guidance=SimpleNamespace(write=lambda b: wrote.append(clock.monotonic())), _next_background=0.0, view=None, autosave=None)
        end = clock.monotonic() + 15.0
        while clock.monotonic() < end:
            g = m.planner.goal
            m.report = Report(clock.monotonic(), g.id if g else 0, "explore")
            if not Mapping.step(me):
                clock.idle += 0.003
        seconds = clock.monotonic() - clock.start
        long = [s for s in steps if s > 0.03]
        print(f"{'with' if search else 'without'} a search, grid {m.grid.state.shape[1] * 0.05:.0f} x {m.grid.state.shape[0] * 0.05:.0f} m: {ring.next - ring.lost} scans read, {ring.lost} lost of {int(seconds * 10)}; "
              f"guidance every {np.median(np.diff(wrote)):.2f} s, longest gap {np.max(np.diff(wrote)):.2f} s" + (f"; search step p50 {np.median(long) * 1e3:.0f} ms ({len(long)} times), state {m.search.state.value}" if search else ""), flush=True)
