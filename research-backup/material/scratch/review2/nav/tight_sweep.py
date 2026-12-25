"""Kinematic robot that starts touching something or almost touching it (clearance c0 between LOW and 0.03 m), goal 1.5-2.5 m away.
    wt_run.sh WORKTREE tight_sweep.py KIND N LOW [-v]            KIND: wall | corner | table | door | hall
"""
import json, os, sys
import numpy as np
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance
from realtime.tests.test_safety_and_planner import Room
from realtime import _core

kind, n, low = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
rng = np.random.default_rng(3)
CFG = NavigatorConfig()


def clear(room, esdf, q):
    m = 9.0
    for d in CFG.local.footprint:
        p = q[:2] + np.array([np.cos(q[2]) * d.x - np.sin(q[2]) * d.y, np.sin(q[2]) * d.x + np.cos(q[2]) * d.y])
        x, y = (p - room.origin) / room.cell - 0.5
        i, j = int(np.floor(x)), int(np.floor(y))
        fx, fy = x - i, y - j
        a, b, c, e = esdf[j, i], esdf[j, i + 1], esdf[j + 1, i], esdf[j + 1, i + 1]
        m = min(m, (a + fx * (b - a)) * (1 - fy) + (c + fx * (e - c)) * fy - d.r)
    return m


def make():
    room = Room(size=8.0)
    if kind == "wall":
        room.box(0.0, -9, 0.1, 9)
        return room, lambda: (rng.uniform(-0.6, -0.15), rng.uniform(-1, 1), rng.uniform(-np.pi, np.pi)), lambda: (rng.uniform(-2.2, -1.2), rng.uniform(-1.5, 1.5))
    if kind == "corner":
        room.box(0.0, -9, 0.1, 9).box(-9, 0.0, 9, 0.1)
        return room, lambda: (rng.uniform(-0.6, -0.15), rng.uniform(-0.6, -0.15), rng.uniform(-np.pi, np.pi)), lambda: (rng.uniform(-2.2, -1.2), rng.uniform(-2.2, -1.2))
    if kind == "table":
        room.box(-0.7, 0.0, 0.7, 0.8)
        return room, lambda: (rng.uniform(-1.1, 1.1), rng.uniform(-0.6, -0.1), rng.uniform(-np.pi, np.pi)), lambda: (rng.uniform(-1.5, 1.5), rng.choice([-1.8, 1.9]))
    if kind == "door":
        w = 0.80
        room.box(0.0, -9, 0.1, -w / 2).box(0.0, w / 2, 0.1, 9)
        return room, lambda: (rng.uniform(-0.35, 0.45), rng.uniform(-0.3, 0.3), rng.uniform(-np.pi, np.pi)), lambda: (rng.choice([-1.8, 1.9]), rng.uniform(-1, 1))
    if kind == "hall":
        w = 0.90
        room.box(-9, -9, 9, -w / 2).box(-9, w / 2, 9, 9)
        return room, lambda: (rng.uniform(-0.5, 0.5), rng.uniform(-0.25, 0.25), rng.uniform(-np.pi, np.pi)), lambda: (rng.choice([-2.0, 2.0]), 0.0)


def run(room, start, goal, seconds=30.0):
    esdf, view, nav = room.esdf(), room.view(), LocalNavigator(NavigatorConfig())
    q, v = np.array(start, float), np.zeros(3)
    r = _core.plan_path(_core.Grid(room.state, esdf, room.cell, room.origin), q[:2], np.array(goal, float), CFG.grid, 1.0)
    if not r.ok:
        return None
    route, g, least, recs, t_free, notes = np.asarray(r.path), Goal(1, np.asarray(r.path)[-1], None), 9.0, 0, None, []
    sway = rng.uniform(0, 6.28)
    for k in range(int(10 * seconds)):
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4)
        T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(0.1 * k, np.eye(4), g, route))
        out = nav.step(0.1 * k, view, T, v, 0.15)
        recs = max(recs, nav._recoveries)
        if out.mode.value in ("arrived", "failed"):
            return out.mode.value, 0.1 * k, recs, least, t_free, notes
        if not notes or notes[-1][1:] != (out.mode.value, out.note):
            notes.append((round(0.1 * k, 1), out.mode.value, out.note))
        v = v + (out.command - v) * np.array([0.25, 0.25, 0.5])
        walking = np.abs(out.command).any()
        q += 0.1 * np.array([*(R @ (v[:2] + [0, 0.05 * np.sin(5 * 0.1 * k + sway) * walking])), v[2]])
        c = clear(room, esdf, q)
        least = min(least, c)
        if t_free is None and c > 0.05:
            t_free = 0.1 * k
    return out.mode.value, seconds, recs, least, t_free, notes


rows = []
while len(rows) < n:
    room, start, goal = make()
    s = start()
    c0 = clear(room, room.esdf(), np.array(s))
    if not low <= c0 < 0.03:
        continue
    gl = goal()
    r = run(room, s, gl)
    if r is not None:
        rows.append((*r, c0, s, gl))
modes = [r[0] for r in rows]
t = np.array([r[1] for r in rows if r[0] == "arrived"] or [np.nan])
deeper = [r[3] - r[6] for r in rows]
print(json.dumps({"kind": kind, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "n": n, "arrived": modes.count("arrived"), "failed": modes.count("failed"), "with_recovery": sum(r[2] > 0 for r in rows),
                  "recoveries": sum(r[2] for r in rows), "median_s": round(float(np.median(t)), 1), "p95_s": round(float(np.percentile(t, 95)), 1), "mean_s": round(float(t.mean()), 2),
                  "free_after_s": round(float(np.mean([r[4] if r[4] is not None else 30.0 for r in rows])), 2), "deepest_below_start": round(min(deeper), 3), "share_deeper_1cm": round(float(np.mean(np.array(deeper) < -0.01)), 2)}))
if "-v" in sys.argv:
    for i, r in enumerate(rows):
        if r[0] != "arrived" or r[2] > 0:
            print("  ", i, r[0], round(r[1], 1), "rec", r[2], "c0", round(r[6], 3), "start", np.round(r[7], 2).tolist(), "goal", np.round(r[8], 2).tolist(), r[5][:6])
