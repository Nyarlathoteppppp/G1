"""dump.py OUT.npz [spec]: decisions of the local planner for 60 random situations, with and without the full table"""
import sys
import numpy as np
from realtime import _core
from realtime.navigation.navigator import NavigatorConfig, _variant
from realtime.tests.test_safety_and_planner import Room
rng, cmd, score, tab = np.random.default_rng(5), [], [], []
for k in range(60):
    R = Room(10.0)
    for _ in range(3):
        x, y = rng.uniform(-3, 3, 2)
        if np.hypot(x, y) > 1.0: R.box(x - .3, y - .3, x + .3, y + .3)
    grid = _core.Grid(R.state, R.esdf(), R.cell, R.origin); field = _core.cost_to_go(grid, np.array([[4.0, 0.0]]), np.zeros(1, np.float32), _core.GridPlannerConfig())
    c = NavigatorConfig().local; c.creep = rng.uniform(-.05, .05, 3)
    for kv in filter(None, (sys.argv[2] if len(sys.argv) > 2 else "").split(",")): a, v = kv.split(":"); setattr(c, a, type(getattr(c, a))(float(v)))
    moving = []
    for p in range(k % 4):
        a = rng.uniform(-np.pi, np.pi); d = rng.uniform(1.0, 3.5); pos = d * np.array([np.cos(a), np.sin(a)]); b = np.arctan2(*(-pos + rng.normal(0, .6, 2))[::-1]); v = rng.uniform(.7, 1.3) * np.array([np.cos(b), np.sin(b)])
        moving.append(_core.MovingDisc(pos, v, 0.22, 0.17))
    pose, vel, told = np.array([0., 0., rng.uniform(-3, 3)]), rng.uniform([0, -.2, -.4], [.5, .2, .4]), rng.uniform([0, -.3, -.6], [.5, .3, .6])
    a = _core.plan_local(grid, pose, vel, field, moving, None, 0.5, 4.0, np.nan, c, 0.13, told)
    c.explain = True; b = _core.plan_local(grid, pose, vel, field, moving, None, 0.5, 4.0, np.nan, c, 0.13, told)
    cmd.append([*a.command, *b.command]); score.append([a.score, b.score, len(moving), a.time_to_contact]); tab.append(np.pad(np.asarray(b.table), ((0, 700 - len(b.table)), (0, 0)), constant_values=np.nan))
np.savez(sys.argv[1], cmd=cmd, score=score, tab=np.array(tab))
