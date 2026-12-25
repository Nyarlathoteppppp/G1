"""How much of the map has been in a picture when a search for something that is not there ends. absent.py SCENE SEED"""
import json, sys, numpy as np
from realtime.semantic_memory.depth import ViewConfig
from realtime.semantic_memory.coverage import surfaces
from realtime.simulation.world import SCENES
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector
from realtime.benchmarks.closed_loop_batch import start_poses
scene, seed = sys.argv[1], int(sys.argv[2])
w = SCENES[scene]()
w.start = tuple(start_poses(scene, seed, 1)[0]) if False else w.start
sim = ClosedLoop(w, RunConfig(seed, 400.0, camera="forward", camera_size=(320, 240), find="unicorn"), detector=SimDetector(DetectorConfig(), seed, ViewConfig(patch=16)))
r = sim.run(); s = r["search"]; q = sim.search
state, esdf, origin = q._snapshot()
from realtime import _core
looked = q.map.things.looked
allc = surfaces(state, origin, sim.core.grid.cell); rest = surfaces(state, origin, sim.core.grid.cell, looked.mask(state.shape, origin, -np.inf))
print(json.dumps({"scene": scene, "seed": seed, "state": s["state"], "ended_at_s": r["time_s"], "seen_at_the_last_look": round(q.looked_at, 3), "ever": round(1 - len(rest) / max(1, len(allc)), 3), "unseen_m": round(len(rest) * 0.05, 1), "collisions": r["collisions"], "path_m": r.get("path_m")}))
for t, text in s["log"]: print(f"  {t:6.1f}  {text}")
