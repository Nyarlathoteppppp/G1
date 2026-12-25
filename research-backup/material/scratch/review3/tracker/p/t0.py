import sys, time; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
# sanity: one walker, compare with the author's watch
for legs in (False, True):
    t0 = time.time(); bad = 0; n = 0; ms = []
    for f in simulate(hall(), [line((2.5, -3.5), (2.5, 3.5), 1.0, 1.0, legs=legs)], 8.0):
        d, c = cover(f, 0); n += 1; ms.append(f["st"].ms_total)
        if f["t"] > 0.5 and d > 0.35 and c < 3: bad += 1; print("uncovered", round(f["t"], 1), round(d, 2), c)
        if round(f["t"] * 10) % 10 == 0: print("legs", legs, round(f["t"], 1), "track dist", round(d, 2), "cells", c, "tracks", [(k.id, k.hits, HAS_WALKS and k.walks, np.round(np.linalg.norm(k.velocity), 2), round(k.radius, 2)) for k in f["m"].tracks], "returns", int((f["who"] == 0).sum()))
    print("legs", legs, "uncovered", bad, "of", n, "ms", np.mean(ms).round(2), "wall", round(time.time() - t0, 1))
