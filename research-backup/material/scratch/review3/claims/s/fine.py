"""fine.py TURN BEFORE K0 K1 DK: the grid of scan8.py with another step, for people who need TURN s to turn round."""
import sys, time, numpy as np
import realtime.tests.test_people as T
from realtime.benchmarks import encounters as E
turn, before, k0, k1, dk = map(float, sys.argv[1:6]); E.TURN = turn
K = np.arange(k0, k1 + 1e-9, dk); g = []; t0 = time.time()
print(f"person turns in {turn} s, before {before}; columns: begins to turn this long after he passed", K.round(2))
for d in (0.8, 1.1, 1.4):
    for v in (0.8, 1.0, 1.2):
        r = [T.cross(before, d, v, turn=k * v)[0] for k in K]; g.append(r); print(f"distance {d} speed {v}: " + " ".join(f"{x:6.2f}" for x in r), flush=True)
g = np.array(g); print("contacts", (g < 0).sum(), "deeper than 5 cm", (g < -0.05).sum(), "of", g.size, "deepest", g.min().round(3), "| by column", (g < 0).sum(0), f"| {time.time()-t0:.0f} s")
