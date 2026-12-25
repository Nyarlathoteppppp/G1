"""Closed loop (simulation): a thing known from an earlier task hangs on the other side of a partition wall, 2 cm in front of it."""
import json
import sys

import numpy as np

from realtime.config import g1
from realtime.geometry import inv, transform
from realtime.runtime.core import RealtimeCore
from realtime.semantic_memory.depth import ViewConfig
from realtime.semantic_memory.objects import Located
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector, word_vector
from realtime.simulation.world import World
from realtime.vision.open_vocabulary import Detections

max_time = float(sys.argv[1])
P = np.array([2.7, 0.83, 0.525])
w = World(name="hall", start=(0.0, 2.0, 0.0), target="extinguisher")
w.floor(-2.0, -3.5, 7.0, 4.5)
w.wall(-2.0, -3.5, 7.0, -3.5).wall(-2.0, 4.5, 7.0, 4.5).wall(-2.0, -3.5, -2.0, 4.5).wall(7.0, -3.5, 7.0, 4.5)
w.wall(1.5, 1.0, 4.0, 1.0)                                                    # partition, 12 cm thick
w.box(5.5, -2.9, 0, 6.5, -2.4, 0.8, color_a=(0.30, 0.42, 0.50), color_b=(0.70, 0.30, 0.25), label="cabinet")
w.box(-1.6, -2.6, 0, -0.9, -1.0, 0.5, color_a=(0.25, 0.30, 0.45), color_b=(0.30, 0.36, 0.52), label="sofa")
w.cylinder(P[0], P[1], 0.25, 0.09, 0.55, color_a=(0.85, 0.06, 0.05), color_b=(0.80, 0.05, 0.05), checker=0, noise=0.03, label="extinguisher")
core = RealtimeCore(g1.core_config())
sim = ClosedLoop(w, RunConfig(0, max_time, camera="forward", camera_size=(320, 240), find="extinguisher"), core,
                 detector=SimDetector(DetectorConfig(), 0, ViewConfig(patch=16)))
V, m = word_vector("extinguisher"), core.map
find, step, goto, seen, goals = m.find, m.semantics.step, m.planner.go_to, [], []


def with_knowledge(*a, **kw):
    q = transform(inv(sim.T_true_map), P[None])[0]                             # what a stored map would know: the right place, 8 views
    for k in range(8):
        m.things.add(sim.robot.t - 5 + 0.1 * k, Detections(np.zeros((1, 4)), np.full(1, 0.5), V[None], np.full(1, SimDetector.shift), np.full(1, SimDetector.scale)),
                     [Located(q, 0.3, 2.0)], 0)
    return find(*a, **kw)


def spy(now):
    out = step(now)
    if out:
        s = m.semantics.seen[-1]
        k = s.found.scores(V)[:, 0] > 0.25 if len(s.positions) else np.zeros(0, bool)
        at = [None if not np.isfinite(p).all() else sim_xyz(p) for p in s.positions[k]]
        seen.append((round(s.t, 1), at, [round(float(v), 2) for v in sim.robot.pose()]))
    return out


def sim_xyz(p):
    return transform(sim.T_true_map, p[None])[0].round(2).tolist()


def spy_goto(position, yaw=None, label="", again=False):
    g = goto(position, yaw, label, again)
    goals.append((round(sim.robot.t, 1), m.search.state.value if m.search else "", sim.to_world(position).round(2).tolist()))
    return g


m.find, m.semantics.step, m.planner.go_to = with_knowledge, spy, spy_goto
r = sim.run()
s = sim.search
print(json.dumps({k: r[k] for k in ("success", "time_s", "path_m", "wall_s")}), "state", s.state.value, "started", round(s.started, 1))
for row in s.log:
    print("   ", row)
print("goals in the world frame (partition at y = 1.0, thing at y = 0.83):", goals)
gone = [t for t, why in s.log if "it is gone" in why]
if gone:
    g = gone[0] + s.started
    after = [x for x in seen if x[0] > g and x[1]]
    print(f"removed at t = {g:.1f}. After that the detector reported the extinguisher in {len(after)} of {sum(x[0] > g for x in seen)} pictures:")
    for x in after[:12]:
        print("      t, place in the world, robot x y yaw", x)
print("things with the name at the end:", [(q.index, sim_xyz(q.position), round(q.score, 2), q.views) for q in m.things.query(V, 0.25)], "ruled out", [(i, sim_xyz(p), y) for i, p, y in s.ruled_out])
