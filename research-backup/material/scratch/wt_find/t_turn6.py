"""Last turns at random goals next to furniture. t_turn4.py N variant..."""
import sys, importlib; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib; corelib.use(sys.argv.pop(1))
import numpy as np
from t_turn import walk, Room, clear
n = int(sys.argv[1]); lo, hi = float(sys.argv[2]), float(sys.argv[3])
rng = np.random.default_rng(0); cases = []
while len(cases) < n:
    kind = rng.integers(3); w = rng.uniform(0.8, 1.1)
    if kind == 0: room = Room().box(-3, -0.06, -w / 2, 0.06).box(w / 2, -0.06, 3, 0.06)                    # a door
    elif kind == 1: room = Room().box(-3, w / 2, 0, w / 2 + 0.8).box(-3, -w / 2 - 0.2, 3, -w / 2)          # the end of an aisle
    else: room = Room().box(-0.7, 0.45, 0.7, 1.2).box(-0.7, -1.2, 0.1, -0.45)                              # between two tables
    e = room.esdf(); goal = rng.uniform(-0.9, 0.9, 2); start = np.array([*rng.uniform(-1.8, 1.8, 2), rng.uniform(-3.1, 3.1)])
    at = lambda p: e[tuple(np.floor((np.array(p)[:2] + 3) / 0.05).astype(int)[::-1])]
    if lo <= at(goal) < hi and at(start) > 0.6 and np.linalg.norm(start[:2] - goal) > 0.8: cases.append((room, start, goal, rng.uniform(-3.1, 3.1), int(rng.integers(1000))))
from realtime import _core
for name in sys.argv[4:]:
    m = importlib.import_module(name); T, ok, C = [], [], []
    for room, start, goal, yaw, seed in cases:
        g = _core.Grid(room.state, room.esdf(), room.cell, room.origin); p = _core.plan_path(g, start[:2], goal, _core.GridPlannerConfig(), 0.3)
        if not p.ok: continue
        c = []; t, mode, q = walk(room, start, goal, yaw, 120.0, drift=(0.0, 0.03, 0.02), seed=seed, route=np.asarray(p.path), nav=m.LocalNavigator(m.NavigatorConfig()), contacts=c)
        T.append(t); ok.append(mode == "arrived"); C.append(c[0])
    T, ok, C = np.array(T), np.array(ok), np.array(C)
    print(f"{name:8s} {len(T)} goals with {lo}-{hi} m of room: arrived {ok.mean():4.0%}, time P50 {np.median(T):3.0f} P90 {np.percentile(T, 90):3.0f} mean {T.mean():4.1f} s, over 25 s {np.mean(T > 25):3.0%}; runs with contact {np.mean(C > 5):3.0%}", flush=True)
