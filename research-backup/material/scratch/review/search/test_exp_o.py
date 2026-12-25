"""Where the time of one search step goes (cProfile), grid as it is after the test walk."""
import cProfile
import pstats

import numpy as np

from realtime.runtime.search import SearchState
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task


def test_profile(run):
    k = Task(run, [])
    k.go(1.0)
    k.s.state = SearchState.EXPLORING
    p = cProfile.Profile()
    p.enable()
    for _ in range(10):
        k.t += 0.6
        k.s.step(k.t)
    p.disable()
    print()
    s = pstats.Stats(p)
    s.sort_stats("cumulative").print_stats(22)
    print("state", k.s.state, "looked", len(k.m.things.looked))
