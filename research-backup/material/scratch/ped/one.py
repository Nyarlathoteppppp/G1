import sys, time, cProfile, pstats
from realtime.benchmarks import encounters as E
t=time.time(); r=E.run(sys.argv[1], int(sys.argv[2])); print(r, round(time.time()-t,1),"s")
if len(sys.argv)>3:
    p=cProfile.Profile(); p.enable(); E.run(sys.argv[1], int(sys.argv[2])); p.disable(); pstats.Stats(p).sort_stats("tottime").print_stats(18)
