import sys, time; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
import cProfile, pstats
from mid import *
w = room(-2, -5, 12, 5); w.walkers = [route([(11, 0.1), (-1.5, 0.1)], 1.0, 3.0)]
p = cProfile.Profile(); p.enable(); run(w, (10, 0), max_time=10); p.disable()
pstats.Stats(p).sort_stats("tottime").print_stats(16)
