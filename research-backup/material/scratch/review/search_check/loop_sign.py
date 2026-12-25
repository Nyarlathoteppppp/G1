"""Closed loop (simulation): a sign on a wall whose centre is 1.65 m above the floor. What do the pictures of the check show?"""
import json
import sys
import time

import numpy as np

from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.semantic_memory.depth import ViewConfig
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector, word_vector
from realtime.simulation.world import World

height, max_time, seed = float(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3])
w = World(name="hall", start=(0.0, 0.0, 0.0), target="sign")
w.floor(-2.0, -2.5, 7.5, 2.5)
w.wall(-2.0, -2.5, 7.5, -2.5).wall(-2.0, 2.5, 7.5, 2.5).wall(-2.0, -2.5, -2.0, 2.5).wall(7.5, -2.5, 7.5, 2.5)
w.box(2.5, 1.7, 0, 3.6, 2.2, 0.8, color_a=(0.30, 0.42, 0.50), color_b=(0.70, 0.30, 0.25), label="cabinet")
w.box(7.40, -0.2, height - 0.15, 7.44, 0.2, height + 0.15, color_a=(0.1, 0.7, 0.2), color_b=(0.1, 0.5, 0.1), checker=0.1, label="sign")
core = RealtimeCore(g1.core_config())
sim = ClosedLoop(w, RunConfig(seed, max_time, camera="forward", camera_size=(320, 240), find="sign"), core,
                 detector=SimDetector(DetectorConfig(miss=0.0), seed, ViewConfig(patch=16)))
V, rows, m = word_vector("sign"), [], core.map
step = m.semantics.step


def spy(now):
    out = step(now)
    if out:
        s = m.semantics.seen[-1]
        k = np.flatnonzero(s.found.scores(V)[:, 0] > 0.25) if len(s.positions) else []
        rows.append((round(s.t, 1), m.search.state.value if m.search else "", len(k), [s.positions[i].round(2).tolist() for i in k], [round(float(v), 2) for v in sim.robot.pose()], [round(float(v)) for i in k for v in s.found.boxes[i]]))
    return out


m.semantics.step = spy
t0 = time.time()
end = lambda: m.search is not None and any("ruled out" in x[1] for x in m.search.log)
r = sim.run()
s = sim.search
print(json.dumps({k: r[k] for k in ("success", "time_s", "path_m", "wall_s")}, default=str), "state", s.state.value)
for x in s.log:
    print("   ", x)
print("pictures (exposure, state when the answer came, signs recognised, their positions, robot, boxes):")
last = None
for x in rows:
    if x[1] in ("checking",) or last in ("checking",) or x[0] < 6:
        print("   ", x)
    last = x[1]
print("things with that name at the end:", [(q.index, q.position.round(2).tolist(), round(q.score, 2), q.views) for q in m.things.query(V, 0.25)])
