"""Kinematic robot close to a wall (clearance 0-0.03 m) while somebody walks past. Counts contacts.
    wt_run.sh WORKTREE tight_person.py N"""
import json, os, sys
from types import SimpleNamespace
import numpy as np
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance
from realtime.tests.test_safety_and_planner import Room

n = int(sys.argv[1])
rng = np.random.default_rng(5)
CFG = NavigatorConfig()


def discs(q):
    return [(q[:2] + np.array([np.cos(q[2]) * d.x - np.sin(q[2]) * d.y, np.sin(q[2]) * d.x + np.cos(q[2]) * d.y]), d.r) for d in CFG.local.footprint]


rows = []
while len(rows) < n:
    width = rng.uniform(1.3, 2.2)
    room = Room(size=9.0).box(-9, -9, 9, 0.0).box(-9, width, 9, 9)
    esdf = room.esdf()
    c0 = rng.uniform(0.0, 0.03)
    yaw = rng.uniform(-0.5, 0.5)
    # move the robot down until it has this clearance
    y = 0.8
    def clear(q):
        out = 9
        for p, r in discs(q):
            i, j = np.floor((p - room.origin) / room.cell).astype(int)
            out = min(out, esdf[j, i] - r)
        return out
    while clear(np.array([-1.0, y, yaw])) > c0:
        y -= 0.005
    q, v = np.array([-1.0, y, yaw]), np.zeros(3)
    person, pv = np.array([rng.uniform(1.0, 3.0), rng.uniform(0.35, width - 0.35)]), np.array([-rng.uniform(0.7, 1.3), 0.0])
    route = np.array([[-1.0, y], [0.5, width / 2], [3.0, width / 2]])
    nav, least, moved = LocalNavigator(NavigatorConfig()), 9.0, 9.0
    hit = False
    for k in range(60):
        now = 0.1 * k
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4)
        T[:2, :2], T[:2, 3] = R, q[:2]
        view = room.view()
        view.tracks.append(SimpleNamespace(position=person.copy(), velocity=pv.copy(), t=now, hits=9, radius=0.25, covariance=np.diag([0.01, 0.01, 0.02, 0.02])))
        nav.accept(Guidance(now, np.eye(4), Goal(1, route[-1]), route))
        out = nav.step(now, view, T, v, 0.15)
        v = v + (out.command - v) * np.array([0.25, 0.25, 0.5])
        q += 0.1 * np.array([*(R @ v[:2]), v[2]])
        person = person + 0.1 * pv
        d = min(np.linalg.norm(p - person) - r - 0.22 for p, r in discs(q))
        if d < least:
            least, moving = d, np.hypot(*v[:2]) > 0.05
        hit |= d < 0
    rows.append((hit, least, moving, clear(q)))
print(json.dumps({"switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "n": n, "contacts": int(sum(r[0] for r in rows)), "contacts_while_moving": int(sum(r[0] and r[2] for r in rows)),
                  "median_gap": round(float(np.median([r[1] for r in rows])), 3), "p10_gap": round(float(np.percentile([r[1] for r in rows], 10)), 3)}))
