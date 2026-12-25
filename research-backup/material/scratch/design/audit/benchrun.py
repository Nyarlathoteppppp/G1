"""Bench runs with traces in the layout of the full simulation. benchrun.py OUT.npy SCENE FIRST N [noise-seed offset]"""
import sys, time
import numpy as np
from realtime.benchmarks import encounters as E
out, scene, first, n = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
res = {}
t0 = time.time()
for s in range(first, first + n):
    tr = []; r = E.run(scene, s, trace=tr)
    rows = [(k["t"], *k["q"], *k["v"], *k["out"].command, k["out"].speed_limit, k["out"].time_to_collision, k["out"].observation_age) for k in tr]
    res[s] = dict(r=r, tr=np.array(rows), P=np.array([[p for p, v in k["people"]] for k in tr]), V=np.array([[v for p, v in k["people"]] for k in tr]), mode=[k["out"].mode.value for k in tr], note=[k["out"].note for k in tr])
np.save(out, res, allow_pickle=True)
print(n, "runs", round(time.time() - t0, 1), "s")
