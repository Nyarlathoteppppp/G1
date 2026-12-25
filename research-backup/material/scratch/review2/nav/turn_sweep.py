"""Kinematic robot, goals with a heading in an empty room: does the watch over the last turn cry wolf?
    wt_run.sh WORKTREE turn_sweep.py N PACE MAX_WZ CREEP     PACE: part of the command that becomes motion, CREEP: sideways drift while it steps [m/s]"""
import json, os, sys
import numpy as np
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance
from realtime.tests.test_safety_and_planner import Room

n, pace, wz, creep = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
rng = np.random.default_rng(2)
room = Room(size=8.0)
view = room.view()
rows = []
for _ in range(n):
    c = NavigatorConfig()
    c.max_yaw_rate = wz
    nav, q, v = LocalNavigator(c), np.array([*rng.uniform(-1.5, 1.5, 2), rng.uniform(-np.pi, np.pi)]), np.zeros(3)
    goal_yaw, start, ph = rng.uniform(-np.pi, np.pi), q.copy(), rng.uniform(0, 6)
    recs, mode, left, inside = 0, "", 0, False
    for k in range(600):
        now = 0.1 * k
        # the map is corrected now and then: the goal moves and turns a little
        shift = 0.0 if k < 40 else 0.10 * np.sin(0.7 * now)
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4)
        T[:2, :2], T[:2, 3] = R, q[:2]
        g = Goal(1, np.array([0.05 * np.sin(0.4 * now), 0.0]), goal_yaw + shift)
        nav.accept(Guidance(now, np.eye(4), g, np.array([q[:2], g.position])))
        out = nav.step(now, view, T, v, 0.15)
        recs = max(recs, nav._recoveries)
        now_in = np.hypot(*(q[:2] - g.position)) < c.goal_radius
        left += inside and not now_in
        inside = now_in
        mode = out.mode.value
        if mode in ("arrived", "failed"):
            break
        v = v + (pace * out.command - v) * np.array([0.25, 0.25, 0.5])
        step = np.abs(out.command).any()
        q += 0.1 * np.array([*(R @ (v[:2] + step * np.array([0.0, creep + 0.04 * np.sin(5 * now + ph)]))), v[2]])
    rows.append((mode, now, recs, left, start.round(2).tolist(), round(goal_yaw, 2)))
print(json.dumps({"n": n, "pace": pace, "max_wz": wz, "creep": creep, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "arrived": sum(r[0] == "arrived" for r in rows), "with_recovery": int(sum(r[2] > 0 for r in rows)),
                  "left_the_goal_again": int(sum(bool(r[3] > 0) for r in rows)), "median_s": round(float(np.median([r[1] for r in rows])), 1), "p95_s": round(float(np.percentile([r[1] for r in rows], 95)), 1)}))
for r in [r for r in rows if r[2] > 0 or r[0] != "arrived"][:5]:
    print("  ", *r)
