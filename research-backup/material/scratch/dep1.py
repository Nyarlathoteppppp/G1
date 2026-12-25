import sys, time; sys.path.insert(0, "/home/user/G1")
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import World
def world(box):
    w = World(name="low", start=(0.0, 0.0, 0.0), goal=(3.5, 0.0, None)).floor(-3, -3, 6, 3)
    w.wall(-3, -3, 6, -3).wall(-3, 3, 6, 3).wall(-3, -3, -3, 3).wall(6, -3, 6, 3)
    return w.box(0.55, -0.25, 0, 0.8, 0.2, 0.12) if box else w
for box, depth in ((True, False), (True, True), (False, True)):
    sim = ClosedLoop(world(box), RunConfig(1, 25.0, depth=depth))
    t0 = time.time(); r = sim.run()
    print(box, depth, {k: r[k] for k in ("success", "mode", "time_s", "path_m", "collisions", "fallen", "min_clearance_m")}, r["core"]["near_field"], round(time.time() - t0, 1))
    print("   ", r["timeline"][:8], r["safety_events"][:6])
    if depth: print(sim.core.lat.table())
