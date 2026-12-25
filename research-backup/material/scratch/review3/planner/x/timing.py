"""Computing time of plan_local with N people around the walking robot, minimum and median of repetitions."""
import sys, time, numpy as np
from realtime import _core
from realtime.tests.test_safety_and_planner import Room
c = _core.LocalPlannerConfig(); c.max_vx = 0.5
room = Room(9.0).box(2.0, 1.0, 2.4, 4.0).box(-1.0, -2.5, 3.0, -2.2)
g = _core.Grid(room.state, room.esdf(), room.cell, room.origin)
f = _core.cost_to_go(g, np.array([[4.0, 0.0]]), np.zeros(1, np.float32), _core.GridPlannerConfig())
rng = np.random.default_rng(0)
def people(n, kind, seed):
    rng = np.random.default_rng([seed, n]); out = []
    for k in range(n):
        a = rng.uniform(-np.pi, np.pi); d = rng.uniform(1.0, 3.5); p = d * np.array([np.cos(a), np.sin(a)])
        if kind == "towards": v = -p / d * rng.uniform(0.6, 1.3)
        else: b = rng.uniform(-np.pi, np.pi); v = rng.uniform(0.4, 1.3) * np.array([np.cos(b), np.sin(b)])
        gait = v if rng.random() < 0.6 else v * 1.6
        out.append(_core.MovingDisc(p, v, 0.22, 0.25, gait))
    return out
for kind in ("random", "towards"):
    for n in (0, 1, 2, 3, 5, 8):
        lows = []
        for seed in range(12):
            m = people(n, kind, seed); t = []
            for _ in range(8):
                r = _core.plan_local(g, np.zeros(3), np.array([0.45, 0.0, 0.0]), f, m, None, 0.5, 1e9, np.nan, c, 0.13, np.array([0.5, 0.0, 0.0]), np.array([0.5, 0.0, 0.0]), 0.3); t.append(r.ms)
            lows.append(min(t))
        print(f"{kind:8s} {n} people: ms min-of-8 over 12 scenes: median {np.median(lows):6.1f} max {max(lows):6.1f}", flush=True)
