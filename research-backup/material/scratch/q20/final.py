import pickle, sys
from types import SimpleNamespace
import numpy as np
sys.argv = ["x"]
exec(open("/tmp/claude-0/s/952302915169/scratchpad/q20/variants.py").read().split("SIGMAS")[0])
from realtime.semantic_memory.objects import locate
from realtime.semantic_memory.depth import PatchDepth
for name in ("focus2", "all2"):
    e = []
    for r in pickle.load(open(f"/tmp/claude-0/s/952302915169/scratchpad/q20/{name}.pkl", "rb")):
        d = PatchDepth(r["depth"], r["points"], r["depth"], r["depth"], r["valid"], pixels=r["pixels"], seen=r["seen"], focal=r["K"][0, 0])
        for b, n in zip(r["boxes"], r["names"]):
            p = locate(d, b)
            e.append(np.nan if p is None else min(outside(p.center, i) for i in world.items if i.label == n))
    e = np.array(e); print(name, len(e), "none", np.isnan(e).sum(), ">0.3", (e > .3).sum(), ">0.6", (e > .6).sum(), ">1", (e > 1).sum())
