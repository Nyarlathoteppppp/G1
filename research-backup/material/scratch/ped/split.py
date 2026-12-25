"""where the time of a plan goes: first pass, number of commands judged, second pass"""
import sys, time
import numpy as np
from realtime import _core
from realtime.navigation.navigator import NavigatorConfig
from realtime.tests.test_safety_and_planner import Room
R = Room(10.0)
for x, y in ((2.0, 1.6), (2.5, -1.4), (-1.5, 1.8)): R.box(x - .3, y - .3, x + .3, y + .3)
c = NavigatorConfig().local; grid = _core.Grid(R.state, R.esdf(), R.cell, R.origin)
field = _core.cost_to_go(grid, np.array([[4.0, 0.0]]), np.zeros(1, np.float32), _core.GridPlannerConfig())
rng = np.random.default_rng(1)
for people in (0, 1, 2, 3, 5):
    t = []
    for k in range(60):
        moving = []
        for p in range(people):
            a = rng.uniform(-np.pi, np.pi); d = rng.uniform(1.2, 3.5); pos = d * np.array([np.cos(a), np.sin(a)]); b = np.arctan2(*(-pos + rng.normal(0, .6, 2))[::-1]); v = rng.uniform(.7, 1.3) * np.array([np.cos(b), np.sin(b)])
            moving.append(_core.MovingDisc(pos, v, 0.22, 0.17))
        best = None
        for _ in range(3):
            r = _core.plan_local(grid, np.array([0., 0., .2]), np.array([.4, 0., 0.]), field, moving, None, 0.5, 4.0, np.nan, c, 0.13)
            best = (r.ms, r.clearance, r.admissible) if best is None or r.ms < best[0] else best
        t.append(best)
    t = np.array(t); print(people, "total P50/P95/max", np.percentile(t[:, 0], [50, 95, 100]).round(2), "first pass", np.percentile(t[:, 1], [50, 95]).round(2), "judged", np.percentile(t[:, 2], [50, 95, 100]), "us per judged", round(1e3 * float(np.sum(t[:, 0] - t[:, 1]) / max(1, np.sum(t[:, 2]))), 1))
