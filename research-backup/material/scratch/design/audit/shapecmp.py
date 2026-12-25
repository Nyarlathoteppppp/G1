import numpy as np
from common import *
full_old = np.load(A + "full_gaps.npy", allow_pickle=True).item()
import json, glob
S = "/tmp/claude-0/s/952302915169/scratchpad/"
hits = {}
for f in sorted(glob.glob(S + "final/r2/loop_crossing_*.txt")):
    for l in open(f):
        if l.startswith("{") and '"seed"' in l:
            r = json.loads(l); hits[r["seed"]] = [(c["t"], int(c["what"][-1])) for c in r["collisions"]]
print("full (old traces, 10 Hz): body gap at the 10 Hz sample just before and after the first MuJoCo contact, and disc gap")
for s, h in hits.items():
    o = full_old[s]; tr = o["tr"]
    for t, w in h:
        i = np.searchsorted(tr[:, 0], t)
        i = min(i, len(tr) - 1)
        b = body_gap(tr[:, 1:4], o["P"][:, w], tr[:, 4:7])
        d = o["P"][i, w] - tr[i, 1:3]; ang = np.degrees((np.arctan2(d[1], d[0]) - tr[i, 3] + np.pi) % (2 * np.pi) - np.pi)
        print(s, t, "walker", w, "dir", ang.round(), "body gap", b[i - 1:i + 1].round(3), "disc gap", o["g"][i - 1:i + 1, w].round(3))
def count(R, rel=6.2):
    disc = {}; body = {}
    for s, (t, q, v, P, g) in R.items():
        m = t > rel
        if not m.any(): continue
        disc[s] = g[m].min(); body[s] = min(body_gap(q[m], P[m, j], v[m]).min() for j in range(3))
    return disc, body
F = {s: (o["tr"][:, 0], o["tr"][:, 1:4], o["tr"][:, 4:7], o["P"], o["g"]) for s, o in full_old.items()}
B = {o.seed: (o.t, o.q, o.v, o.P, o.g) for o in bench(np.load(A + "bench_1000.npy", allow_pickle=True).item())}
for name, R in (("full", F), ("bench", B)):
    d, b = count(R)
    print(name, "runs", len(d), "disc<0:", sorted(s for s in d if d[s] < 0), "body<0:", sorted(s for s in b if b[s] < 0), "body<.05", sorted(s for s in b if b[s] < .05), "body<.1", sum(v < .1 for v in b.values()), "body<.2", sum(v < .2 for v in b.values()))
