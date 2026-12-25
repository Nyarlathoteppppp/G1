"""full.py FILE...: full simulation batches side by side, and pairwise over the starts that all of them have"""
import json, sys, numpy as np
R = {}
for f in sys.argv[1:]:
    rows = [json.loads(l) for l in open(f) if l.startswith("{")]
    R[f.split("/")[-1].rsplit("_", 1)[0]] = {r["seed"]: r for r in rows if "seed" in r}
common = sorted(set.intersection(*(set(r) for r in R.values())))
def hits(r): return [c for c in r["collisions"] if c["t"] > 6.5]
for n, r in R.items():
    for name, S in (("all", sorted(r)), ("common", common)):
        x = [r[s] for s in S]; t = np.array([y["time_s"] for y in x]); g = np.array([y.get("min_pedestrian_gap_m", np.nan) for y in x], float)
        c = [(s, h["what"], h["t"], h["approach"]) for s in S for h in hits(r[s])]
        print(f"{n:18s} {name:6s} n {len(x)} arrived {sum(y['mode']=='arrived' for y in x)} contact runs {len({k[0] for k in c})} fallen {sum(y['fallen'] for y in x)} time p50 {np.median(t):.1f} mean {t.mean():.1f} p95 {np.percentile(t,95):.1f} gap p5 {np.nanpercentile(g,5):.2f} p50 {np.nanmedian(g):.2f} path {np.median([y['path_m'] for y in x]):.1f} stood {np.mean([y.get('standing_s', np.nan) for y in x]):.1f}", c if name == "all" else "")
N = list(R)
for n in N[1:]:
    d = np.array([R[n][s]["time_s"] - R[N[0]][s]["time_s"] for s in common]); b = np.random.default_rng(0).choice(d, (4000, len(d))).mean(1)
    print(f"{n} minus {N[0]}: {d.mean():+.2f} s [{np.percentile(b,2.5):+.2f}, {np.percentile(b,97.5):+.2f}], median {np.median(d):+.2f}, n {len(d)}")
