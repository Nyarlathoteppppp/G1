"""pair.py BASE.jsonl NEW.jsonl: the same seeds of two batches side by side; only the seeds that both have"""
import json, sys
import numpy as np
a, b = ({r["seed"]: r for r in map(json.loads, open(f))} for f in sys.argv[1:3])
k = sorted(set(a) & set(b)); hit = lambda r: any(c["allowed"] for c in r["contacts"])
f = lambda x: (sum(r["mode"] == "arrived" for r in x), sum(map(hit, x)), np.percentile([r["time_s"] for r in x if r["mode"] == "arrived"] or [np.nan], [50, 95, 100]).round(1).tolist(), round(float(np.mean([r["gap_m"] for r in x])), 3), round(float(np.median([r["path_m"] for r in x])), 1))
print(len(k), "seeds | arrived, runs with contact, time P50/P95/max, mean smallest gap, path"); print(" base", f([a[i] for i in k])); print("  new", f([b[i] for i in k]))
print("  contact only in base", [i for i in k if hit(a[i]) and not hit(b[i])], "only in new", [i for i in k if hit(b[i]) and not hit(a[i])], "in both", [i for i in k if hit(a[i]) and hit(b[i])])
print("  not arrived: base", [i for i in k if a[i]["mode"] != "arrived"], "new", [i for i in k if b[i]["mode"] != "arrived"])
d = sorted(((b[i]["time_s"] - a[i]["time_s"], i) for i in k), reverse=True); print("  slower by more than 10 s:", [(i, round(x, 1)) for x, i in d if x > 10][:20], "faster:", [(i, round(x, 1)) for x, i in d[::-1] if x < -10][:10], "mean", round(float(np.mean([x for x, _ in d])), 2))
