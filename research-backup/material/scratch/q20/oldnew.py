import pickle, sys
import numpy as np
sys.argv = ["x"]
exec(open("/tmp/claude-0/s/952302915169/scratchpad/q20/variants.py").read().split("SIGMAS")[0])
from realtime.semantic_memory.objects import locate
from realtime.semantic_memory.depth import PatchDepth
for name in ("focus2", "all2"):
    old, new = [], []
    for r in pickle.load(open(f"/tmp/claude-0/s/952302915169/scratchpad/q20/{name}.pkl", "rb")):
        d = PatchDepth(r["depth"], r["points"], r["depth"], r["depth"], r["valid"], pixels=r["pixels"], seen=r["seen"], focal=r["K"][0, 0])
        for b, n in zip(r["boxes"], r["names"]):
            it = [i for i in world.items if i.label == n]
            p, q = patches(r, b), locate(d, b)
            old.append(np.nan if p is None else min(outside(p, i) for i in it)); new.append(np.nan if q is None else min(outside(q.center, i) for i in it))
    for t, e in (("old", np.array(old)), ("new", np.array(new))):
        print(name, t, len(e), "none", np.isnan(e).sum(), *[f">{x}: {(e > x).sum()}" for x in (.3, .6, 1)])
