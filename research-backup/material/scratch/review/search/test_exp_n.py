"""CPU time of one search step against the extent of the grid (the mapped area plus its unknown rim)."""
import time

import numpy as np

from realtime.runtime.search import SearchState
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task


def cpu(f, n=5):
    out = []
    for _ in range(n):
        t = time.process_time()
        f()
        out.append(1e3 * (time.process_time() - t))
    return float(np.median(out))


def test_extent(run):
    for side in (0, 60, 90, 120):
        k = Task(run, [])
        m = k.m
        if side:
            m.grid._grow(np.array([-side / 2, -side / 2]), np.array([side / 2, side / 2]))
        k.go(1.0)
        snap = cpu(lambda: k.s._snapshot())
        k.s.state = SearchState.EXPLORING

        def explore():
            k.t += 0.6
            k.s.step(k.t)

        def plan():
            m.planner._last = -np.inf
            p = m.packet
            m.planner.update(k.t, m.grid, p.local, p.T_odom_imu, m.backend.T_map_odom, m.T_map_body()[:2, 3], m.report)
        s = cpu(explore)
        g = cpu(plan)
        print(f"\ngrid {m.grid.state.shape} = {m.grid.state.shape[1] * 0.05:.0f} x {m.grid.state.shape[0] * 0.05:.0f} m: snapshot {snap:.0f} ms, one search step ({k.s.state.value}) {s:.0f} ms every 0.5 s, one global plan {g:.0f} ms every {m.planner.cfg.replan_period} s", end="")
    print()


def test_rounds(run):
    """What the loop of `Mapping.step` does when one background round takes that long: one scan per round, 10 scans/s, ring of 24."""
    for busy in (0.15, 0.3, 0.45, 0.55, 0.8):
        t = next_bg = next_search = 0.0
        read = lost = 0
        while t < 60.0:
            have = int(t * 10) - read - lost
            if have > 24:
                lost += have - 24
                have = 24
            work = 0.0
            if have:
                read, work = read + 1, 0.02                  # on_packet
            if t >= next_bg:
                next_bg = t + 0.2
                if t >= next_search:
                    next_search, work = t + 0.5, work + busy
            t += max(work, 0.003)
        print(f"search step of {busy:.2f} s: {read} scans read, {lost} lost in 60 s")
