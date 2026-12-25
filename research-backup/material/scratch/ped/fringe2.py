import numpy as np, sys
import realtime.tests.test_people as T
from realtime import _core
from realtime.simulation.world import Walker
real = _core.LocalMap; last = {}
class Spy:
    def __init__(self, *a): self.m = real(*a)
    def __getattr__(self, k): return getattr(self.m, k)
    def update(self, t, xyz, origin, foot, *a):
        r = self.m.update(t, xyz, origin, foot, *a); last.update(xyz=xyz.copy(), idx=np.array(self.m.dynamic_index)); return r
_core.LocalMap = Spy
x, y0, y1, v, seed, lo, hi = 2.0, -2.5, 0.0, (0.1, 0.0), int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
w = T.hall(Walker([(x, y0), (x, y1)], speed=1.0, start=0.5)); stop = 0.5 + abs(y1 - y0)
for t, local, p, _ in T.watch(w, stop + hi, seed, velocity=v):
    if t - stop < lo: continue
    P = last["xyz"]; d = P[last["idx"]]; near = np.hypot(d[:, 0] - p[0][0], d[:, 1] - p[0][1]) < 0.8
    print(f"t+{t-stop:.1f} moving {len(d)} within 0.8 m {near.sum()}", "at", (d[near] - [*p[0], 0]).round(2)[:12].tolist(), "| tracks", [(k.id, k.hits, k.walks, np.round(k.position - p[0], 2).tolist(), np.round(k.velocity, 2).tolist(), round(k.radius, 2), round(t - k.t, 2) if hasattr(k, "t") else "") for k in local.tracks])
