import cProfile, pstats, sys
from realtime.benchmarks import encounters as E
E.run("crowd", 3005, max_time=8)
p = cProfile.Profile(); p.enable(); E.run(sys.argv[1], int(sys.argv[2])); p.disable()
pstats.Stats(p).sort_stats("tottime").print_stats(14)
