import cProfile, pstats, sys, time
from realtime.benchmarks import encounters as E
t0 = time.perf_counter(); c0 = time.process_time()
p = cProfile.Profile(); p.enable(); r = E.run(sys.argv[1], int(sys.argv[2])); p.disable()
print("wall", round(time.perf_counter() - t0, 1), "cpu", round(time.process_time() - c0, 1), "simulated", r["time_s"])
pstats.Stats(p).sort_stats("tottime").print_stats(12)
