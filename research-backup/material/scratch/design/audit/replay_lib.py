import numpy as np
from realtime.simulation.world import SCENES
W = SCENES["crossing"]().walkers
def s_of(w, p, v):
    best = None
    for k in range(len(w._r) - 1):
        a, d = w._r[k], w._r[k + 1] - w._r[k]; L = np.linalg.norm(d); u = np.clip((p - a) @ d / L ** 2, 0, 1); e = np.linalg.norm(a + u * d - p) + (0 if v @ d >= 0 else 1)
        if best is None or e < best[0] - 1e-9: best = e, w._l[k] + u * L
    return best[1]
def init(o, k): return dict(t=o.t[k], q=o.q[k], v=o.v[k], s=[s_of(w, o.P[k, m], o.V[k, m]) for m, w in enumerate(W)], last=o.exec[k])
