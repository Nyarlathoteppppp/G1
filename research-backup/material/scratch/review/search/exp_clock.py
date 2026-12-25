"""Closed loop (simulation): a thing that hangs higher than the camera sees from the standing place."""
import json
import sys
import time

import numpy as np

from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.semantic_memory.depth import ViewConfig
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector, word_vector
from realtime.simulation.world import WALL_A, World

height, max_time = float(sys.argv[1]), float(sys.argv[2])
w = World(name="hall", start=(0.0, 0.0, 0.0), target="clock")
w.floor(-1.6, -3.0, 9.0, 3.0)
w.wall(-1.6, -3.0, 9.0, -3.0).wall(-1.6, 3.0, 9.0, 3.0).wall(-1.6, -3.0, -1.6, 3.0).wall(9.0, -3.0, 9.0, 3.0)
w.box(2.5, 2.2, 0, 3.6, 2.7, 0.8, color_a=(0.30, 0.42, 0.50), color_b=(0.70, 0.30, 0.25), label="cabinet")
w.box(4.5, -2.8, 0, 6.0, -2.2, 0.5, color_a=(0.25, 0.30, 0.45), color_b=(0.30, 0.36, 0.52), label="sofa")
w.box(8.90, 0.1, height - 0.2, 8.94, 0.5, height + 0.2, color_a=(0.9, 0.9, 0.9), color_b=(0.1, 0.1, 0.1), checker=0.1, label="clock")
core = RealtimeCore(g1.core_config())
sim = ClosedLoop(w, RunConfig(0, max_time, camera="forward", camera_size=(320, 240), find="clock"), core,
                 detector=SimDetector(DetectorConfig(), 0, ViewConfig(patch=16)))
seen, V = [], word_vector("clock")
step = core.map.semantics.step


def spy(now):
    out = step(now)
    if out:
        s = core.map.semantics.seen[-1]
        k = s.found.scores(V)[:, 0] > 0.25 if len(s.positions) else np.zeros(0, bool)
        seen.append((round(s.t, 1), int(k.sum()), s.positions[k].round(2).tolist()))
    return out


core.map.semantics.step = spy
t0 = time.time()
r = sim.run()
print(json.dumps({k: r[k] for k in ("success", "time_s", "path_m", "search", "wall_s")}, default=str, indent=1))
print("clock in the map frame", core.map.things.query(V, 0.25), "ruled out", sim.search.ruled_out)
done = [t for t, why in sim.search.log if "it is gone" in why]
g = done[0] + sim.search.started if done else None
if g:
    after = [s for s in seen if s[0] > g]
    print(f"removed at t = {g:.1f}; since then {len(after)} pictures, the clock recognised in {sum(s[1] > 0 for s in after)} of them, with a position in {sum(any(np.isfinite(p).all() for p in s[2]) for s in after)}")
    print("before:", [s for s in seen if s[0] <= g and s[1]][:3], "... pictures of the check:", [s for s in seen if g - 4 < s[0] <= g])
    print("after:", [s for s in after if s[1]][:8])
np.savez("/tmp/claude-0/s/952302915169/scratchpad/review/search/clock_trace.npz", trace=np.array(sim.trace))
