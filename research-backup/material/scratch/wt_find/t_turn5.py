"""The slow cases of t_turn4 in detail. t_turn5.py N lo hi variant [case]"""
import sys, importlib; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import numpy as np
from t_turn import walk, Room, clear
from realtime import _core
n = int(sys.argv[1]); lo, hi = float(sys.argv[2]), float(sys.argv[3])
rng = np.random.default_rng(0); cases = []
while len(cases) < n:
    kind = rng.integers(3); w = rng.uniform(0.8, 1.1)
    if kind == 0: room = Room().box(-3, -0.06, -w / 2, 0.06).box(w / 2, -0.06, 3, 0.06)
    elif kind == 1: room = Room().box(-3, w / 2, 0, w / 2 + 0.8).box(-3, -w / 2 - 0.2, 3, -w / 2)
    else: room = Room().box(-0.7, 0.45, 0.7, 1.2).box(-0.7, -1.2, 0.1, -0.45)
    e = room.esdf(); goal = rng.uniform(-0.9, 0.9, 2); start = np.array([*rng.uniform(-1.8, 1.8, 2), rng.uniform(-3.1, 3.1)])
    at = lambda p: e[tuple(np.floor((np.array(p)[:2] + 3) / 0.05).astype(int)[::-1])]
    if lo <= at(goal) < hi and at(start) > 0.6 and np.linalg.norm(start[:2] - goal) > 0.8: cases.append((room, start, goal, rng.uniform(-3.1, 3.1), int(rng.integers(1000)), kind, w))
m = importlib.import_module(sys.argv[4]); only = [int(k) for k in sys.argv[5].split(",")] if len(sys.argv) > 5 else None
for i, (room, start, goal, yaw, seed, kind, w) in enumerate(cases):
    g = _core.Grid(room.state, room.esdf(), room.cell, room.origin); p = _core.plan_path(g, start[:2], goal, _core.GridPlannerConfig(), 0.3)
    if not p.ok or (only is not None and i not in only): continue
    if only: print(f"case {i}: {('door', 'aisle', 'tables')[kind]} {w:.2f} m, start {np.round(start, 2)} goal {np.round(goal, 2)} yaw {yaw:.2f}, route {p.length:.1f} m, room {room.esdf()[int((goal[1]+3)/.05), int((goal[0]+3)/.05)]:.2f}")
    t, mode, q = walk(room, start, goal, yaw, 120.0, drift=(0.0, 0.03, 0.02), seed=seed, route=np.asarray(p.path), nav=m.LocalNavigator(m.NavigatorConfig()), verbose=only is not None)
    if only is None and (t > 25 or mode != "arrived"): print(f"case {i}: {('door', 'aisle', 'tables')[kind]} {w:.2f} m, start {np.round(start, 2)} goal {np.round(goal, 2)} yaw {yaw:.2f}, route {p.length:.1f} m: {mode} {t:.0f} s at {np.round(q, 2)}")
