"""rate.py FILE...: contacts and gaps per meeting in the conflict scene, on the seeds that all files have"""
import json, sys
import numpy as np
R = {f.split("/")[-1].rsplit("_", 1)[0]: {r["seed"]: r for r in map(json.loads, open(f))} for f in sys.argv[1:]}
S = sorted(set.intersection(*(set(r) for r in R.values())))
print(len(S), "seeds")
for n, r in R.items():
    g = [r[s]["meetings"] if isinstance(r[s]["meetings"], list) else [r[s]["gap_m"]] for s in S]; a = np.concatenate(g); t = np.array([r[s]["time_s"] for s in S])
    w = sum(x["approach"] > .1 for s in S for x in r[s]["contacts"])
    print(f"  {n:22s} meetings {len(a):4d} contact {100 * np.mean(a < 0):5.2f} %  < 5 cm {100 * np.mean(a < .05):5.2f} %  < 10 cm {100 * np.mean(a < .1):5.1f} %  < 20 cm {100 * np.mean(a < .2):5.1f} %  P5/P50 {np.percentile(a, 5):5.2f} {np.median(a):5.2f} | walked into {w:2d} | arrived {sum(r[s]['mode'] == 'arrived' for s in S):3d} time {t.mean():5.1f} max {t.max():5.1f} path {np.mean([r[s]['path_m'] for s in S]):5.2f}")
