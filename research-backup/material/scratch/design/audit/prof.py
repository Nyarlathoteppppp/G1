import sys, cProfile, pstats
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
import bench2 as B2, hybrid as H
p = cProfile.Profile(); p.enable(); r = B2.run("crossing", 1000, B2.FULL, hook=H.Real(1000, 1), live=H.Live, max_time=16.0); p.disable()
pstats.Stats(p).sort_stats("tottime").print_stats(14)
