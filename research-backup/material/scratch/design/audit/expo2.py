"""One definition for all: a pass = walker 0 or 2 gets level with the robot within 1.5 m after 6.2 s; contact = after release, seeds 1029 and 1031 (hit before release) left out."""
from common import *
import json, os
OUT = {1029, 1031}
def add(o):
    o.v = o.v if o.v is not None else np.gradient(o.q, o.t, axis=0); return o
G = np.load(A + "full_gaps.npy", allow_pickle=True).item(); old = []
for s, d in G.items():
    o = Run(); tr = d["tr"]; o.seed = s; o.t, o.q, o.v, o.cmd, o.limit = tr[:, 0], tr[:, 1:4], tr[:, 4:7], tr[:, 7:10], tr[:, 10]; o.P, o.V, o.g = d["P"], d["V"], d["g"]; old.append(o)
new = [full(f) for f in sorted(glob.glob(A + "rec/*.pkl"))]
B = bench(np.load(A + "bench_1000.npy", allow_pickle=True).item())
def show(name, R):
    R = [o for o in R if o.seed not in OUT]
    n = c = cb = T = 0; off = []; near = []; mv = []
    for o in R:
        P = passes(o); n += len(P); off += [p[2] for p in P]; near += [p[3] for p in P]; mv += [p[4] for p in P]
        m = o.t > 6.2; T += (o.t[m][-1] - 6.2); b = np.stack([body_gap(o.q[m], o.P[m][:, j], o.v[m]) for j in range(3)], 1); cb += (b.min() < 0); c += (o.g[m].min() < 0)
    near = np.array(near); off = np.array(off)
    print(f"{name:22s} runs {len(R)} | time {T / len(R):.1f} s | passes per run {n / len(R):.2f} | offset 10 25 50 % {np.percentile(off, [10, 25, 50]).round(2)} | pass with disc gap < 0.2: {(near < .2).mean():.2f}, < 0.1: {(near < .1).mean():.2f} | moving at the pass {(np.array(mv) > .2).mean():.2f} | runs touching: outline {cb}, discs {c}")
S16 = {o.seed for o in new}
show("full, with the defect", old); show("bench as it is", B)
print("the 16 recorded seeds only"); show("full, with the defect", [o for o in old if o.seed in S16]); show("full, without it", new); show("bench as it is", [o for o in B if o.seed in S16])
for v in ("bench", "timing", "real", "noghost"):
    f = A + f"ser/{v}_crossing.jsonl"
    if not os.path.exists(f): continue
    R = [json.loads(l) for l in open(f)]
    for which, sel in (("all", lambda s: s not in OUT), ("the 16", lambda s: s in S16 - OUT)):
        Z = [r for r in R if sel(r["seed"])]
        if len(Z) < 10: continue
        off = [q[2] for r in Z for q in r["passes"]]
        print(f"{v:8s} {which:7s} runs {len(Z)} | time {np.mean([r['time_s'] for r in Z]) - 6.2:.1f} s | passes per run {np.mean([len(r['passes']) for r in Z]):.2f} | offset {np.percentile(off, [10, 25, 50]).round(2)} | runs touching: outline {sum(min(r['body']) < 0 for r in Z)}, discs {sum(min(r['disc']) < 0 for r in Z)} {[(r['seed'], r['noise']) for r in Z if min(r['body']) < 0]}")
