"""A person has taken over (or the robot is not armed) and the robot never moves: how does the whole search end?
The local navigator is replaced by its timing measured in test_exp_e.py with the real one (a goal fails after 57.5 s, a frontier is given up every 58.8 s, an exhausted
exploration fails at once), so that a long time can be simulated. MapServer, GlobalPlanner and ObjectSearch are real."""
import time

import numpy as np

from realtime.runtime.messages import Report
from realtime.runtime.search import SearchState
from realtime.semantic_memory.coverage import surfaces
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task


def test_until_the_end(run):
    k = Task(run)
    m, looked = k.m, k.m.things.looked
    looked._set(looked.xy[:0], looked.owner[:0], looked.t[:0])              # no picture has shown anything yet
    start = m.T_map_body()[:2, 3].copy()
    goal, since, gave_up, wall = 0, k.t, 0, time.time()
    quick = 0
    while not k.s.done and time.time() - wall < 270 and k.t - k.s.started < 7200:
        k.t += 0.5 if quick else 4.0
        quick = max(0, quick - 1)
        g = m.planner.goal
        if g is not None and g.id != goal:
            goal, since, quick = g.id, k.t, 3
        mode = "idle" if g is None else "goto" if g.position is not None else "explore"
        if g is not None and g.position is not None and k.t - since > 57.5:
            mode, quick = "failed", 3
        elif g is not None and g.position is None:
            if m.planner.exhausted:
                mode, quick = "failed", 3
            elif k.t - since > 58.8:
                gave_up, since, quick = gave_up + 1, k.t, 3
        m.report = Report(k.t, goal, mode, give_up=gave_up, safety="latched", reasons=["manual_takeover"])
        m.background(k.t)
    state, _, origin = k.s._snapshot()
    everything = surfaces(state, origin, m.grid.cell)
    mask = looked.mask(state.shape, origin, -np.inf)
    ij = np.floor((everything - origin) / m.grid.cell).astype(int)
    print(f"\nthe robot never moved ({np.linalg.norm(m.T_map_body()[:2, 3] - start):.2f} m), no picture was taken: {k.s.state.value} after {k.t - k.s.started:.0f} s, {gave_up} frontiers given up; "
          f"{mask[ij[:, 1], ij[:, 0]].mean():.0%} of the known surfaces are stored as looked at")
    for row in k.s.log:
        print("   ", row)
