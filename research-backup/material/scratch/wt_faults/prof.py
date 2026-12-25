import cProfile, pstats, sys
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
sim = ClosedLoop(SCENES[sys.argv[1]](), RunConfig(0, float(sys.argv[2])))
p = cProfile.Profile(); p.enable(); r = sim.run(); p.disable()
print(r["time_s"], r["wall_s"])
pstats.Stats(p).sort_stats("tottime").print_stats(28)
