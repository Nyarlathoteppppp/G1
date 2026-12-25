"""Which cases touch, and how does it start?"""
import sys, importlib; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import numpy as np
import t_turn
from t_turn import Room, clear
from realtime import _core
src = open("/tmp/claude-0/s/952302915169/scratchpad/wt_find/t_turn5.py").read().split("m = importlib")[0]
sys.argv = ["x", "60", sys.argv[1], sys.argv[2], sys.argv[3]]
exec(src)
m = importlib.import_module(sys.argv[4]); tot = []
for i, (room, start, goal, yaw, seed, kind, w) in enumerate(cases):
    g = _core.Grid(room.state, room.esdf(), room.cell, room.origin); p = _core.plan_path(g, start[:2], goal, _core.GridPlannerConfig(), 0.3)
    if not p.ok: continue
    nav = m.LocalNavigator(m.NavigatorConfig()); c, log, first = [], [], None
    step0 = nav.step
    def step(now, view, T, v, age, released=None, _s=step0):
        out = _s(now, view, T, v, age, released=released)
        log.append((now, T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0]), *out.command, *nav.drift.bias, *v, out.note, out.mode.value)); return out
    nav.step = step
    t, mode, q = t_turn.walk(room, start, goal, yaw, 120.0, drift=(0.0, 0.03, 0.02), seed=seed, route=np.asarray(p.path), nav=nav, contacts=c)
    tot.append((c[0], i, mode, round(t)))
    if c[0] > 50 and len([x for x in tot if x[0] > 50]) == 1:
        e = room.esdf(); k0 = next(k for k, l in enumerate(log) if clear(room, e, l[1:4]) < -0.005)
        print(f"case {i} {kind} {w:.2f} goal {np.round(goal, 2)} yaw {yaw:.2f}: first deep contact at {log[k0][0]:.1f} s")
        for l in log[max(0, k0 - 8):k0 + 25:2]:
            print(f"  {l[0]:5.1f} at ({l[1]:.2f},{l[2]:.2f},{l[3]:.2f}) clear {clear(room, e, l[1:4]):.3f} cmd {np.round(l[4:7], 2)} bias {np.round(l[7:10], 3)} v {np.round(l[10:13], 2)} {l[14]}/{l[13]}")
print(sorted(tot, reverse=True)[:8], "contact-free:", sum(x[0] == 0 for x in tot), "of", len(tot))
