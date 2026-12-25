import glob, sys, pickle
import numpy as np
from common import *
F = [full(f) for f in sorted(glob.glob(A + "rec/*.pkl"))]
B = {o.seed: o for o in bench(np.load(A + "bench_1000.npy", allow_pickle=True).item())}
print("full runs", [o.seed for o in F])
for name, R in (("full", F), ("bench", [B[o.seed] for o in F])):
    P = [p for o in R for p in passes(o)]
    off = np.array([p[2] for p in P]); g = np.array([p[3] for p in P]); v = np.array([p[4] for p in P])
    T = sum(len(o.t[o.t > 6.2]) for o in R) * .1
    print(name, "time", round(T), "passes of walkers 0, 2 within 1.5 m:", len(P), "offset quantiles 10 25 50 75", np.percentile(off, [10, 25, 50, 75]).round(2), "gap", np.percentile(g, [10, 25, 50, 75]).round(2), "gap<0", (g < 0).sum(), "<.1", (g < .1).sum(), "<.2", (g < .2).sum(), "robot moving >.2 at the pass", (v > .2).mean().round(2))
    m = np.concatenate([np.array(o.mode)[o.t > 6.2] for o in R]); n = np.concatenate([np.array(o.note)[o.t > 6.2] for o in R])
    print("   modes", {k: round((m == k).sum() * .1, 1) for k in np.unique(m)}, "notes", {k: round((n == k).sum() * .1, 1) for k in np.unique(n) if k})
    c = np.concatenate([np.hypot(o.cmd[:, 0], o.cmd[:, 1])[o.t > 6.2] for o in R]); l = np.concatenate([o.limit[o.t > 6.2] for o in R])
    print("   planned speed zero", round((c < .05).sum() * .1, 1), "s; limit < .45:", round((l < .45).sum() * .1, 1), "s; limit<=.25", round((l <= .2501).sum() * .1, 1))
