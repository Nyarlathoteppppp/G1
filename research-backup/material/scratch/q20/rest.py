import pickle, sys
import numpy as np
sys.argv = ["x"]
exec(open("/tmp/claude-0/s/952302915169/scratchpad/q20/variants.py").read().split("SIGMAS")[0])
from realtime.semantic_memory.objects import locate
from realtime.semantic_memory.depth import PatchDepth
for r in pickle.load(open("/tmp/claude-0/s/952302915169/scratchpad/q20/all2.pkl", "rb")):
    d = PatchDepth(r["depth"], r["points"], r["depth"], r["depth"], r["valid"], pixels=r["pixels"], seen=r["seen"], focal=r["K"][0, 0])
    for b, n in zip(r["boxes"], r["names"]):
        p = locate(d, b); e = min(outside(p.center, i) for i in world.items if i.label == n)
        if e > .3: print(f"{n:12s} box {b.round().astype(int).tolist()} error {e:.2f} at {p.center.round(2).tolist()} distance {p.distance:.2f} size {p.size:.2f} eye {np.round(r['eye'],2).tolist()}")
