"""counted2.py X EDGE ROBOT_SPEED SEED PILLAR_Y: what is counted, and what the track makes of it."""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/ped")
import grazing2 as G
import realtime.tests.test_people as T
from realtime import _core
from realtime.simulation.world import Walker
x, edge, v, seed, py = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]), float(sys.argv[5])
t0, c = G.place(edge, -2.7, x, 1.2, (v, 0.0), py)
w = T.hall(Walker([(x, 3.0), (x, -2.7)], speed=1.2, start=0.5, loop=True)); w.cylinder(*c, 0.0, 0.25, 2.5)
real = _core.LocalMap; last = {}
class Spy:
    def __init__(self, *a): self.m = real(*a)
    def __getattr__(self, k): return getattr(self.m, k)
    def update(self, t, xyz, origin, foot, *a):
        r = self.m.update(t, xyz, origin, foot, *a); last.update(xyz=xyz.copy(), idx=np.array(self.m.dynamic_index), eye=np.array(origin)); return r
_core.LocalMap = Spy
for t, local, p, vel in T.watch(w, t0 + 1.4, seed, velocity=(v, 0.0)):
    if not -1.0 < t - t0 < 1.4: continue
    P, q, o = last["xyz"], p[0], last["eye"][:2]; body = (np.hypot(P[:, 0] - q[0], P[:, 1] - q[1]) < 0.26) & (P[:, 2] > 0.2) & (P[:, 2] < 1.7)
    n = np.zeros(len(P), bool); n[last["idx"]] = True; k = T.nearest(local, q)
    u = (q - o) / np.linalg.norm(q - o); s = np.array([-u[1], u[0]]); side = (P[:, :2] - q) @ s; f = lambda m: np.quantile(side[m], [.025, .975]).round(2) if m.any() else None
    print(f"{t-t0:5.2f} person ({q[0]:.2f},{q[1]:.2f}) range {np.linalg.norm(q-o):.2f} returns {body.sum():3d} {f(body)} counted {(body & n).sum():3d} {f(body & n)} others counted {(n & ~body).sum():3d} | track err {k.position[0]-q[0]:5.2f} {k.position[1]-q[1]:5.2f} v {k.velocity[0]:5.2f} {k.velocity[1]:5.2f} r {k.radius:.2f} id {k.id} hits {k.hits}")
