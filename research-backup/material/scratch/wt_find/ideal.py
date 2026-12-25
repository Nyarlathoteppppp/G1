"""Shortest sensible way from every start to the thing on the true map, against what the robot walked."""
import json, sys
import numpy as np
from realtime import _core
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.world import SCENES
w = SCENES["office"]()
cell = 0.05; lo = np.array([-2.0, -4.0]); shape = (160, 310)
esdf = np.array([[max(0, w.clearance(np.array([lo[0] + (i + .5) * cell, lo[1] + (j + .5) * cell]))) for i in range(shape[1])] for j in range(shape[0])], np.float32)
state = np.where(esdf > 0, 1, 2).astype(np.uint8)
g = _core.Grid(state, esdf, cell, lo)
rows = [json.loads(l) for l in open(sys.argv[1]) if l.startswith("{")]
starts = start_poses("office", 10, seed=7)
for r in rows:
    if r["task"] not in ("again", "moved"): continue
    s = starts[r["seed"]]
    p = _core.plan_path(g, np.array(s[:2]), np.array([11.35, 2.35]), _core.GridPlannerConfig(), 1.0)
    first = r["log"][1][0] if r["task"] == "moved" else r["duration_s"]
    print(r["task"], r["seed"], f"ideal {p.length:.1f} m, walked {r['path_m']} m" if r["task"] == "again" else f"ideal {p.length:.1f} m", f"time to the place {first:.0f} s -> {p.length / max(1, first - 6):.2f} m/s", r["log"][1][1][:60])
