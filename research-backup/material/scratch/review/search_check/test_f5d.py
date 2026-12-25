"""Finding 5: best and median CPU time of the parts of a search step against the size of the grid, and what a limit to known cells would save."""
import time

import numpy as np

from realtime import _core
from realtime.runtime.search import SearchState
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task


def cpu(f, n):
    out = []
    for _ in range(n):
        t = time.process_time()
        f()
        out.append(1e3 * (time.process_time() - t))
    return f"{min(out):.0f}/{np.median(out):.0f}"


def test_cost(run):
    print()
    for side in (0, 57, 67, 82, 100):
        k = Task(run, [])
        m, s = k.m, k.s
        if side:
            m.grid._grow(np.array([-side / 2, -side / 2]), np.array([side / 2, side / 2]))
        k.go(1.0)
        state, esdf, origin = s._snapshot()
        here = m.T_map_body()[None, :2, 3]
        whole = _core.Grid(state, esdf, 0.05, origin)
        known = state.copy()
        known[state == 0] = 2                                # unknown closed: how much of the time goes into the unknown
        only = _core.Grid(known, esdf, 0.05, origin)

        def step():
            s.state, s.ended = SearchState.EXPLORING, None
            k.t += 0.6
            s._next = -np.inf
            s.step(k.t)
        print(f"   grid {state.shape[1] * 0.05:.0f} x {state.shape[0] * 0.05:.0f} m, {(state != 0).mean():.1%} known; CPU ms best/median: cost_to_go {cpu(lambda: _core.cost_to_go(whole, here, np.zeros(1, np.float32)), 5)}, "
              f"the same with the unknown closed {cpu(lambda: _core.cost_to_go(only, here, np.zeros(1, np.float32)), 5)}, snapshot {cpu(s._snapshot, 5)}, search step while exploring {cpu(step, 5)}, planner.update {cpu(lambda: (setattr(m.planner, '_last', -np.inf), m.planner.update(k.t, m.grid, m.packet.local, m.packet.T_odom_imu, m.backend.T_map_odom, here[0], m.report)), 5)}", flush=True)
