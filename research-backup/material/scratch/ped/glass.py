"""glass.py SEED FORBID [SECONDS] [X Y YAW]: one run in the hall with the glass wall; prints the way and the supervisor's reports"""
import json, sys, time
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
seed, forbid, seconds = int(sys.argv[1]), sys.argv[2] == "1", float(sys.argv[3]) if len(sys.argv) > 3 else 60.0
w = SCENES["glass"]()
if len(sys.argv) > 6:
    w.start = tuple(float(v) for v in sys.argv[4:7])
t0 = time.time(); s = ClosedLoop(w, RunConfig(seed, seconds, forbid=forbid)); r = s.run()
tr = np.array(s.trace)
print(json.dumps({"forbid": forbid, "seed": seed, "wall_s": round(time.time() - t0, 1), **{k: r[k] for k in ("success", "mode", "time_s", "path_m", "min_clearance_m", "collisions", "fallen")}}, default=str))
print("gate", [(round(float(t), 2), *map(str, g)) for t, *g in s.gate])
x = [(round(float(q[0]), 1), round(float(q[1]), 2), round(float(q[2]), 2)) for q in tr[::20]]
print(x)
