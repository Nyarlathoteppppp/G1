import sys, json; sys.path.insert(0, sys.argv[1])
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
sim = ClosedLoop(SCENES[sys.argv[2]](), RunConfig(int(sys.argv[3]), float(sys.argv[4])))
r = sim.run()
np.save(sys.argv[5], np.array(sim.trace)); print(sys.argv[1:4], r["timeline"][:4], r["success"], r["time_s"], r["wall_s"])
