import sys, time, json
from realtime.benchmarks import encounters as E
for a in sys.argv[2:]:
    t = time.time(); r = E.run(sys.argv[1], int(a)); print(json.dumps(r)[:400], round(time.time() - t, 1), "s")
