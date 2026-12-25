import pickle, sys
import numpy as np
sys.argv = ["x"]
exec(open("/tmp/claude-0/s/952302915169/scratchpad/q20/variants.py").read().split("for name in sys.argv")[0])
rows = pickle.load(open("/tmp/claude-0/s/952302915169/scratchpad/q20/all2.pkl", "rb"))
sel = ["old patches", "count s=0.0 0.25", "count s=0.03 0.25", "count s=0.03 0.4", "center s=0.0 0.4"]
print("name        box                      true_d  " + "  ".join(f"{s:>18s}" for s in sel))
for r in rows:
    for b, n in zip(r["boxes"], r["names"]):
        e = []
        for v in sel:
            p = V[v](r, b); it = [i for i in world.items if i.label == n]
            e.append(np.nan if p is None else min(outside(p, i) for i in it))
        if max(e) > .3:
            d = min(np.linalg.norm(np.array(i.center) - r["eye"]) for i in world.items if i.label == n)
            print(f"{n:12s}{str(b.round().astype(int).tolist()):26s}{d:5.1f}  " + "  ".join(f"{x:18.2f}" for x in e))
