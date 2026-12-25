"""Search for a thing that stands behind the robot in a closed hallway of a given width. Full lock-step simulation.

    bash wt_run.sh /home/user/wt/r_nav hall_search.py WIDTH [SEED]
"""
import json, os, sys
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector
from realtime.simulation.world import World
from realtime.semantic_memory.depth import ViewConfig

width, seed = float(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 0
half = width / 2 + 0.06                       # the walls are 0.12 m thick
w = World(name=f"hall {width}", start=(0.0, 0.0, 0.0), goal=None, target="extinguisher")
w.floor(-4.2, -half - 0.1, 4.2, half + 0.1)
w.wall(-4, -half, 4, -half).wall(-4, half, 4, half).wall(-4, -half, -4, half).wall(4, -half, 4, half)
w.cylinder(-3.6, half - 0.06 - 0.12, 0.25, 0.09, 0.55, color_a=(0.85, 0.06, 0.05), color_b=(0.80, 0.05, 0.05), checker=0, noise=0.03, label="extinguisher")
sim = ClosedLoop(w, RunConfig(seed, 100.0, camera="forward", camera_size=(320, 240), find="extinguisher"), detector=SimDetector(DetectorConfig(), seed, ViewConfig(patch=16)))
r = sim.run()
s = r["search"]
print(json.dumps({"width": width, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "success": r["success"], "state": s["state"], "time_s": r["time_s"],
                  "share_of_the_surfaces_seen": round(sim.search.looked_at, 2), "true_start_and_end": [w.start, [round(float(v), 2) for v in sim.robot.pose()]], "collisions": r["collisions"]}))
for t, text in s["log"]:
    print(f"  {t:6.1f}  {text}")
