"""Cost of choosing among several candidates: `resolve` floods the whole grid once, and `standoff_poses` once more per candidate; every candidate that has to be put off starts it all again. All in one background round."""
import time

import numpy as np

from realtime import _core
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task, at, found


def test_choose(run):
    calls = [0]
    inner = _core.cost_to_go

    def counted(*a):
        calls[0] += 1
        return inner(*a)
    _core.cost_to_go = counted
    try:
        print()
        for side in (0, 82):
            for name, places in (("6 reachable", [(6.0, -2.0), (0.0, 3.0), (-2.0, -2.0), (10.0, 3.0), (12.5, -2.0), (4.0, 3.2)]),
                                 ("6 with no room to stand, outside of the walls", [(6.0, -6.0), (0.0, 8.0), (-8.0, -2.0), (10.0, 8.0), (18.5, -2.0), (4.0, 8.2)])):
                k = Task(run, [])
                if side:
                    k.m.grid._grow(np.array([-side / 2, -side / 2]), np.array([side / 2, side / 2]))
                for x, y in places:
                    for n in range(3):
                        k.m.things.add(k.t - 5 + n, found("cup"), [at(x, y, -0.3)], 0)
                calls[0], t = 0, time.process_time()
                r = k.s._choose(k.t, 0.25)
                ms = 1e3 * (time.process_time() - t)
                g = k.m.grid
                print(f"   grid {g.state.shape[1] * 0.05:.0f} x {g.state.shape[0] * 0.05:.0f} m, {name}: one _choose takes {ms:.0f} ms CPU, {calls[0]} floods, result {r}, {len(k.s.postponed)} put off {[w for _, _, w in k.s.postponed]}", flush=True)
    finally:
        _core.cost_to_go = inner
