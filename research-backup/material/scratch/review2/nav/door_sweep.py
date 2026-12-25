"""Kinematic robot (as in realtime/tests/test_safety_and_planner.py: walk) through a door of a given width, from many starts.
    wt_run.sh WORKTREE door_sweep.py WIDTH [N] [DEPTH]          DEPTH: thickness of the wall [m]
Counts what happens until the goal 2 m behind the door is reached."""
import json, os, sys
import numpy as np
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance
from realtime.tests.test_safety_and_planner import Room
from realtime.safety.supervisor import SafetySupervisor

width, n = float(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 60
depth = float(sys.argv[3]) if len(sys.argv) > 3 else 0.10
rng = np.random.default_rng(1)
SUP = SafetySupervisor()


def run(shift, start, seconds=30.0):
    """shift: where the door lies relative to the cells of the map."""
    room = Room(size=8.0)
    for y0, y1 in ((-9, shift - width / 2), (shift + width / 2, 9)):
        room.box(0.0, y0, depth, y1)
    view, nav = room.view(), LocalNavigator(NavigatorConfig())
    # the true edges, for the contact check, are those of the cells that are occupied
    q, v = np.array(start, float), np.zeros(3)
    route = np.array([start[:2], [-0.4, shift], [depth + 0.4, shift], [2.0, shift]], float)
    goal, least, stood, recs, modes = Goal(1, route[-1], None), 9.0, 0.0, 0, []
    for k in range(int(10 * seconds)):
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4)
        T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(0.1 * k, np.eye(4), goal, route))
        out = nav.step(0.1 * k, view, T, v, 0.15)
        recs = max(recs, nav._recoveries)
        if out.mode.value in ("arrived", "failed"):
            return out.mode.value, 0.1 * k, recs, least, stood
        v = v + (out.command - v) * np.array([0.25, 0.25, 0.5])
        q += 0.1 * np.array([*(R @ v[:2]), v[2]])
        stood += 0.1 * (np.hypot(*v[:2]) < 0.04 and abs(v[2]) < 0.06)
        for d in nav.cfg.local.footprint:
            p = q[:2] + np.array([np.cos(q[2]) * d.x - np.sin(q[2]) * d.y, np.sin(q[2]) * d.x + np.cos(q[2]) * d.y])
            i, j = np.floor((p - room.origin) / room.cell).astype(int)
            least = min(least, float(ESDF[0][j, i]) - d.r) if ESDF else least
    return out.mode.value, seconds, recs, least, stood


ESDF = []
rows = []
for k in range(n):
    shift = float(rng.uniform(-0.025, 0.025))
    start = (-float(rng.uniform(0.6, 1.8)), shift + float(rng.uniform(-0.7, 0.7)), float(rng.uniform(-1.2, 1.2)))
    room = Room(size=8.0)
    for y0, y1 in ((-9, shift - width / 2), (shift + width / 2, 9)):
        room.box(0.0, y0, depth, y1)
    ESDF[:] = [room.esdf()]
    rows.append((*run(shift, start), shift, *start))
modes = [r[0] for r in rows]
t = np.array([r[1] for r in rows if r[0] == "arrived"] or [np.nan])
print(json.dumps({"width": width, "depth": depth, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "n": n, "arrived": modes.count("arrived"), "failed": modes.count("failed"),
                  "not_yet": n - modes.count("arrived") - modes.count("failed"), "with_recovery": sum(r[2] > 0 for r in rows), "median_s": round(float(np.median(t)), 1), "p95_s": round(float(np.percentile(t, 95)), 1),
                  "stood_s": round(float(np.mean([r[4] for r in rows])), 1), "least_clearance_cells": round(min(r[3] for r in rows), 3)}))
for r in rows:
    if r[0] != "arrived" and "-v" in sys.argv:
        print("  ", r)
