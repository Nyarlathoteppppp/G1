"""How long one call of `ObjectSearch.step` can block the mapping loop: many candidates without a standing place. CPU time of this process, not wall time."""
import time

import numpy as np

from realtime.runtime.search import SearchState
from realtime.simulation.detector import word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task, at, found


def test_many(run):
    for n in (0, 6, 12, 40):
        k = Task(run, [])
        rng = np.random.default_rng(0)
        # seen through windows or on top of the furniture: inside the wall at y = 4 and in the shelf, no room around with 0.4 m clearance and a line of sight
        for i in range(n):
            p = (-3.0 + 16.0 * i / max(1, n), 4.25, 0.3)
            for t in range(2):
                k.m.things.add(k.t - 5 + t, found("cup"), [at(*p, size=0.2)], 0)
        k.m.planner.open_frontiers = lambda *a: []
        calls = []
        inner = k.s._resolve
        k.s._resolve = lambda c: (calls.append(len(c)), inner(c))[1]
        took = []
        for _ in range(4):
            k.t += 0.5
            t = time.process_time()
            k.s.step(k.t)
            took.append(1e3 * (time.process_time() - t))
        print(f"\n{n} candidates ({len(k.m.things)} things): CPU time of the first steps {[round(x) for x in took]} ms, {len(calls)} calls of _resolve with {sum(calls)} targets, state {k.s.state.value}, put off {len(k.s.postponed)}; {[w for _, _, w in k.s.postponed][:3]}")
