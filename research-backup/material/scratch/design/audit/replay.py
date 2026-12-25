"""Every pass of a walker in the recorded full runs, repeated in the plane from the same state some seconds earlier.
replay.py OUT.npy LEADS NOISES OPT(bench|full) FILE..."""
import sys, time, json
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
from common import *
import bench2 as B2
from realtime.simulation.world import SCENES
out, leads, noises, opt = sys.argv[1], [float(x) for x in sys.argv[2].split(",")], int(sys.argv[3]), {"bench": B2.BENCH, "full": B2.FULL}[sys.argv[4]]
W = SCENES["crossing"]().walkers
def s_of(w, p, v):
    """Arc length of a walker from where it is and where it goes."""
    best = None
    for k in range(len(w._r) - 1):
        a, d = w._r[k], w._r[k + 1] - w._r[k]; L = np.linalg.norm(d); u = np.clip((p - a) @ d / L ** 2, 0, 1); e = np.linalg.norm(a + u * d - p) + (0 if v @ d >= 0 else 1)
        if best is None or e < best[0] - 1e-9: best = e, w._l[k] + u * L
    return best[1]
t0 = time.time(); rows = []
for f in sys.argv[5:]:
    o = full(f)
    for (tp, j, off, g, sp, sc, i) in events(o):
        true = -0.01 if any(w == j and abs(t - tp) < 1.0 for t, w in o.contacts) else body_gap(o.q[max(0, i - 12):i + 13], o.P[max(0, i - 12):i + 13, j], o.v[max(0, i - 12):i + 13]).min()
        for lead in leads:
            k = np.searchsorted(o.t, tp - lead)
            if o.t[k] < 6.2: continue
            init = dict(t=o.t[k], q=o.q[k], v=o.v[k] - [0, 0, 0], s=[s_of(w, o.P[k, m], o.V[k, m]) for m, w in enumerate(W)], last=o.exec[k])
            for z in range(noises):
                r = B2.run("crossing", o.seed, opt, noise=100 + z, init=init, until=tp + 1.2)
                rows.append((o.seed, tp, j, off, true, lead, z, r["body"][j], r["disc"][j], g))
np.save(out, np.array(rows)); R = np.array(rows)
print(len(R), "replays", round(time.time() - t0, 1), "s")
for lead in leads:
    m = R[:, 5] == lead
    hit = R[m, 4] < 0
    print(f"lead {lead}: passes {len(np.unique(R[m][:, :2], axis=0))}, touched in the full simulation {len(np.unique(R[m][hit][:, :2], axis=0))}; plane: touch rate where the full one touched {np.mean(R[m][hit, 7] < 0) if hit.any() else np.nan:.2f}, elsewhere {np.mean(R[m][~hit, 7] < 0):.3f}")
