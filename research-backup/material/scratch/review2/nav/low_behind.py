"""Switched on with the hands almost at a table; behind the robot stands something low (0.25 m) that the LiDAR on the head cannot see
from there. Does the robot back off into it? Full lock-step simulation.

    bash wt_run.sh WORKTREE low_behind.py FRONT BEHIND GOAL_X GOAL_Y [SEED]      FRONT: robot centre to table [m], BEHIND: robot centre to the low thing [m]
"""
import json, os, sys
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import World

front, behind, gx, gy = map(float, sys.argv[1:5])
seed = int(sys.argv[5]) if len(sys.argv) > 5 else 0
w = World(name="table", start=(0.0, 0.0, 0.0), goal=(gx, gy, None))
w.floor(-4, -4, 5, 4).wall(-4, -4, 5, -4).wall(-4, 4, 5, 4).wall(-4, -4, -4, 4).wall(5, -4, 5, 4)
w.box(front, -0.8, 0, front + 0.8, 0.8, 0.75, label="table").box(-behind - 0.3, -0.5, 0, -behind, 0.5, 0.25, label="low box")
sim = ClosedLoop(w, RunConfig(seed, 40.0))
r = sim.run()
tr = np.array(sim.trace)
at = {k: v for k, v in r.items() if k in ("mode", "time_s", "collisions", "contacts", "falls", "safety", "min_clearance", "goal_distance_m")}
print(json.dumps({"front": front, "behind": behind, "goal": [gx, gy], "seed": seed, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], **at, "least_x": round(float(tr[:, 1].min()), 2)}))
