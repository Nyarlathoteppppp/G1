"""Which returns of the person at the edge of the shadow are taken for moving, and how free was their voxel known to be?"""
import numpy as np
import realtime.tests.test_people as T
from realtime import _core
from realtime.config import g1
from realtime.simulation.sensors import Mid360
from realtime.simulation.world import Walker
w = T.hall(Walker([(0.9, 3.0), (0.9, -2.7)], speed=1.2, start=0.5, loop=True)); w.cylinder(0.553, -1.74, 0.0, 0.25, 2.5)
turned = 0.5 + 5.7 / 1.2
real = _core.LocalMap.update; last = {}
class Spy:
    def __init__(self, *a): self.m = _core_LocalMap(*a)
    def __getattr__(self, k): return getattr(self.m, k)
    def update(self, t, xyz, origin, foot, *a):
        last["xyz"] = xyz.copy(); last["d"] = np.array(self.m.occupied_voxels()) if t > turned - 0.9 and t < turned + 1 else None
        r = self.m.update(t, xyz, origin, foot, *a); last["idx"] = np.array(self.m.dynamic_index) if hasattr(self.m, "dynamic_index") else None
        return r
_core_LocalMap = _core.LocalMap; _core.LocalMap = Spy
try:
    for t, local, p, v in T.watch(w, turned + 1.0, 1, velocity=(0.1, 0.0)):
        if not -0.9 < t - turned < 1: continue
        x = last["xyz"]; q = p[0]; near = np.hypot(x[:, 0] - q[0], x[:, 1] - q[1]) < 0.26; body = near & (x[:, 2] > 0.2) & (x[:, 2] < 1.7)
        k = T.nearest(local, q); idx = last["idx"]
        n = np.zeros(len(x), bool)
        if idx is not None and len(idx): n[idx] = True
        print(f"{t-turned:5.2f} person's returns {body.sum():3d} x {np.quantile(x[body,0],[.05,.95]).round(2) - q[0]}", f"counted {(body & n).sum():3d} x {(np.quantile(x[body & n,0],[.05,.95]).round(2) - q[0]) if (body&n).any() else None}" if idx is not None else "", f"track x err {k.position[0]-q[0]:5.2f} v {k.velocity[0]:5.2f}")
finally:
    _core.LocalMap = _core_LocalMap
