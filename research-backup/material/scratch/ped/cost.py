"""CPU time of one local plan, by number of people around. cost.py [key:value,...]"""
import sys, time
import numpy as np
from realtime import _core
from realtime.navigation.navigator import NavigatorConfig
from realtime.tests.test_safety_and_planner import Room
R = Room(10.0); 
for x, y in ((2.0, 1.6), (2.5, -1.4), (-1.5, 1.8)): 
    try: R.box(x - .3, y - .3, x + .3, y + .3)
    except Exception: pass
view = R.view(); c = NavigatorConfig().local
for kv in filter(None, (sys.argv[1] if len(sys.argv) > 1 else "").split(",")):
    k, v = kv.split(":"); setattr(c, k, type(getattr(c, k))(float(v)))
grid = _core.Grid(R.state, R.esdf(), R.cell, R.origin)
field = _core.cost_to_go(grid, np.array([[4.0, 0.0]]), np.zeros(1, np.float32), _core.GridPlannerConfig())
rng = np.random.default_rng(1); out = {}
for people in (0, 1, 2, 3, 5):
    t = []
    for k in range(60):
        moving = []
        for p in range(people):
            a = rng.uniform(-np.pi, np.pi); d = rng.uniform(1.2, 3.5); pos = d * np.array([np.cos(a), np.sin(a)]); b = np.arctan2(*(-pos + rng.normal(0, .6, 2))[::-1]); v = rng.uniform(.7, 1.3) * np.array([np.cos(b), np.sin(b)])
            moving.append(_core.MovingDisc(pos, v, 0.22, 0.17))
        t0 = time.thread_time()
        r = _core.plan_local(grid, np.array([0., 0., rng.uniform(-.5, .5)]), np.array([.4, 0., 0.]), field, moving, None, 0.5, 4.0, np.nan, c, 0.13)
        t.append(1e3 * (time.thread_time() - t0))
    out[people] = np.percentile(t, [50, 95, 100]).round(1).tolist()
print("candidates", r.candidates, "ms of CPU, P50/P95/max, by people:", out)
