"""How many returns make the cluster that moves the track of somebody who stands, and how many come from him altogether?"""
import numpy as np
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
share, jumps = [], []
for (x, y0, y1) in ((2.0, -2.5, 0.0), (1.2, -2.5, 0.3), (3.5, -2.5, 0.5)):
    for v in ((0.0, 0.0), (0.1, 0.0)):
        for seed in range(2):
            w = T.hall(Walker([(x, y0), (x, y1)], speed=1.0, start=0.5)); stop = 0.5 + abs(y1 - y0); before = 0.0
            for t, local, p, _ in T.watch(w, stop + 8.0, seed, velocity=v):
                if t <= stop + 1.5: continue
                P = last["xyz"]; near = (np.hypot(P[:, 0] - p[0][0], P[:, 1] - p[0][1]) < 0.4) & (P[:, 2] > 0.3); n = np.zeros(len(P), bool); n[last["idx"]] = True
                k = [k for k in local.tracks if np.linalg.norm(k.position - p[0]) < 0.4]
                fast = max([float(np.linalg.norm(q.velocity)) for q in k], default=0.0); share.append(((n & near).sum(), near.sum(), fast, len(k)))
                if fast > 0.3 > before: print(f"x {x} robot {v[0]} seed {seed} t+{t-stop:.1f}: {(n & near).sum()} of {near.sum()} returns move, speed {fast:.2f}, tracks here {len(k)}")
                before = fast
s = np.array(share); print("share of the returns that seem to move, p50 p90 p99 max", np.quantile(s[:, 0] / np.maximum(s[:, 1], 1), [.5, .9, .99, 1]).round(3), "number", np.quantile(s[:, 0], [.5, .9, .99, 1]))
