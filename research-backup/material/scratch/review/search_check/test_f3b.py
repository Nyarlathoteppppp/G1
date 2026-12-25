"""Finding 3, exploring: what does a closed gate do to the list of frontiers? Same loop as test_f3."""
import numpy as np

from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task

from test_f3 import stand


def test_frontiers(run):
    k = Task(run)
    plan = k.m.planner
    k.go(0.6)
    grid = lambda: __import__("realtime")._core.Grid(*(lambda s: (s[0], s[1], 0.05, s[2]))(k.s._snapshot()))
    print("\nstate", k.s.state.value, "open frontiers", len(plan.open_frontiers(grid(), k.m.T_map_body()[:2, 3])))
    for n in range(5):
        stand(k, 60.0, wall=45.0)
        print(f"   {k.t - k.s.started:.0f} s with the gate closed, no step made: state {k.s.state.value}, frontiers given up {len(plan._visited)}, still open {len(plan.open_frontiers(grid(), k.m.T_map_body()[:2, 3]))}, exhausted {plan.exhausted}, log {[w for _, w in k.s.log[-2:]]}", flush=True)
        if k.s.done:
            break
