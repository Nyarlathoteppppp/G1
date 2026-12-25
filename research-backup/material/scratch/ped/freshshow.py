"""freshshow.py OUT SCENE TAG...: the blocks of fresh.sh put together, compared over the starts that all versions have; the first one is the reference"""
import glob, json, sys, numpy as np
from math import comb
out, scene, tags = sys.argv[1], sys.argv[2], sys.argv[3:]
R = {}
for t in tags:
    R[t] = {}
    for f in glob.glob(f"{out}/{t}.{scene}.*.txt"):
        for l in open(f):
            if l.startswith("{"):
                r = json.loads(l)
                if "seed" in r: R[t][r["seed"]] = r
common = sorted(set.intersection(*(set(r) for r in R.values())))
hits = lambda r: [c for c in r["collisions"] if c["t"] > 6.5]
for t in tags:
    x = [R[t][s] for s in common]; T = np.array([y["time_s"] for y in x]); g = np.array([y.get("min_pedestrian_gap_m") or np.nan for y in x], float)
    c = [(s, h["what"], round(h["t"], 1), h["approach"]) for s in common for h in hits(R[t][s])]
    print(f"{t:8s} n {len(x)} (own {len(R[t])}) arrived {sum(y['mode']=='arrived' for y in x)} runs with contact {len({k[0] for k in c})} fallen {sum(y['fallen'] for y in x)} time p50 {np.median(T):.1f} mean {T.mean():.1f} p95 {np.percentile(T,95):.1f} max {T.max():.1f} gap p5 {np.nanpercentile(g,5):.2f} p50 {np.nanmedian(g):.2f} stood {np.mean([y.get('standing_s', np.nan) for y in x]):.1f}", c)
for t in tags[1:]:
    d = np.array([R[t][s]["time_s"] - R[tags[0]][s]["time_s"] for s in common]); b = np.random.default_rng(0).choice(d, (4000, len(d))).mean(1)
    a = [bool(hits(R[t][s])) for s in common]; z = [bool(hits(R[tags[0]][s])) for s in common]
    n10, n01 = sum(p and not q for p, q in zip(a, z)), sum(q and not p for p, q in zip(a, z)); n = n10 + n01
    p = min(1.0, 2 * sum(comb(n, k) for k in range(min(n10, n01) + 1)) / 2 ** n) if n else 1.0
    print(f"{t} minus {tags[0]}: {d.mean():+.2f} s [{np.percentile(b,2.5):+.2f}, {np.percentile(b,97.5):+.2f}], median {np.median(d):+.2f}; contact only in {t} {n10}, only in {tags[0]} {n01}, exact p {p:.3f}")
