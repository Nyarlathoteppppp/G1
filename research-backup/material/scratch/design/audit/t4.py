import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
import bench2 as B2, hybrid as H, hybrid_slow as HS
from realtime.benchmarks import encounters as E
S = [tuple(x) for x in np.load(A + "starts_crossing.npy")]; E._starts = lambda scene, n: S
for m in (HS, H):
    for s in (1010, 1003):
        t0 = time.time(); r = B2.run("crossing", s, B2.FULL, hook=m.Real(s, 1), live=m.Live); print(m.__name__, s, r["mode"], r["time_s"], r["path_m"], r["body"], round(time.time() - t0, 1), "s")
