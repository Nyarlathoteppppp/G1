"""st.py DIR SCENE [NAME...]: variants of one scene, over the seeds that all of them have finished"""
import json, sys, glob, numpy as np
d, scene, names = sys.argv[1], sys.argv[2], sys.argv[3:]
R = {}
for f in sorted(glob.glob(f"{d}/*_{scene}.jsonl")):
    n = f.split("/")[-1][: -len(scene) - 7]
    if not names or n in names: R[n] = {r["seed"]: r for r in map(json.loads, open(f))}
common = sorted(set.intersection(*(set(r) for r in R.values())))
print(scene, "seeds", len(common), common[:1], common[-1:])
for n, r in R.items():
    x = [r[s] for s in common]; c = [k for y in x for k in y["contacts"] if k["allowed"]]; g = np.array([v for y in x for v in y.get("meetings", [y["gap_m"]])])
    t = np.array([y["time_s"] for y in x]); d0 = t - np.array([R[list(R)[0]][s]["time_s"] for s in common])
    print(f"  {n:18s} arrived {sum(y['mode']=='arrived' for y in x):3d}/{len(x)} contact runs {sum(any(k['allowed'] for k in y['contacts']) for y in x):2d} contacts {len(c):2d} (walked into {sum(k['approach']>0.1 for k in c)}) of {len(g)} | gap <5cm {(g<0.05).sum()} <10cm {(g<0.1).sum()} p5 {np.percentile(g,5):.2f} p50 {np.median(g):.2f} | time mean {t.mean():.1f} p50 {np.median(t):.1f} p95 {np.percentile(t,95):.1f} ({d0.mean():+.1f}) path {np.mean([y['path_m'] for y in x]):.1f}")
