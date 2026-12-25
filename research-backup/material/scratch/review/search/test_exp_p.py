"""Which part of the grid does the search flood? And the real `cancel` request of the mapping process while the search is asking."""
import time
from types import SimpleNamespace

import numpy as np

from realtime import _core
from realtime.runtime import contract
from realtime.runtime.processes import Mapping
from realtime.simulation.detector import word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task


def test_flood(run):
    k = Task(run, [])
    m = k.m
    state, esdf, origin = k.s._snapshot()
    g, here = _core.Grid(state, esdf, 0.05, origin), m.T_map_body()[None, :2, 3]
    out = []
    for _ in range(5):
        t = time.process_time()
        travel = _core.cost_to_go(g, here, np.zeros(1, np.float32))
        out.append(1e3 * (time.process_time() - t))
    print(f"\ngrid {state.shape}, known cells {(state != 0).mean():.1%}, cells with a finite cost {np.isfinite(travel).mean():.1%} (unknown ones among them {np.isfinite(travel[state == 0]).mean():.0%}), cost_to_go {np.median(out):.0f} ms CPU")
    y, x = np.nonzero(state != 0)
    s = np.s_[y.min():y.max() + 1, x.min():x.max() + 1]
    g2 = _core.Grid(state[s].copy(), esdf[s].copy(), 0.05, origin + np.array([x.min(), y.min()]) * 0.05)
    out = []
    for _ in range(5):
        t = time.process_time()
        _core.cost_to_go(g2, here, np.zeros(1, np.float32))
        out.append(1e3 * (time.process_time() - t))
    print(f"the same on the known part only {state[s].shape}: {np.median(out):.0f} ms CPU; ring of the odometry packets: {contract.CAPACITY[contract.ODOM][0]} slots")


def test_cancel_request(run):
    """`Mapping._request` as it is, with the real MapServer, on requests like those of `app.py find` and `app.py cancel`."""
    k = Task(run, [("cup", CUP, 3)])
    m, now, said = k.m, time.monotonic(), []
    m.semantics.texts.clear()
    me = SimpleNamespace(map=m, inbox=SimpleNamespace(reply=lambda q, a: said.append((q["do"], a))))
    Mapping._request(me, {"do": "find", "phrase": "cup"})
    m.background(now + 0.2)
    Mapping._request(me, {"do": "cancel"})
    print("\nanswers of the mapping process:", said, "| goal", m.planner.goal, "| search", m.search.state.value)
    m.background(now + 0.4)
    m.semantics.texts["cup"] = word_vector("cup")              # the answer to the picture that was already with the detector
    m.background(now + 0.6)
    print("0.4 s after the cancel:", m.search.state.value, "| goal", m.planner.goal, "| guidance goal", m.guidance(now + 0.6).goal)
