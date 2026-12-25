"""Score of the true thing against how much of it is in the picture and how large it appears."""
import json
from pathlib import Path
import numpy as np
from realtime.geometry import make, inv, transform
from realtime.semantic_memory.depth import R_FLU_RDF
z = np.load("/tmp/claude-0/s/952302915169/scratchpad/near_fp/near.npz"); c, names = z["can"], z["phrases"].tolist()
truth = json.load(open("/home/user/work/semantic_memory/out2/truth.json")); v = np.load("/home/user/work/semantic_memory/out2/views.npz")
out = []
for i, t, q, j, dist, score in c:
    b = np.array(truth[names[int(q)]][int(j)], float); lo, hi = b[::2], b[1::2]
    g = np.stack(np.meshgrid(*[np.linspace(a, e, 9) for a, e in zip(lo, hi)], indexing="ij"), -1).reshape(-1, 3)
    p = transform(inv(v["T_map_flu"][int(i)] @ make(R_FLU_RDF)), g)
    front = p[:, 2] > 0.2
    px = 320 * p[:, :2] / np.maximum(p[:, 2:], 1e-3) + [319.5, 239.5]
    inside = front & (px >= 0).all(1) & (px[:, 0] < 640) & (px[:, 1] < 480)
    e = np.linalg.norm(np.maximum(0, np.maximum(lo - v["T_map_flu"][int(i)][:3, 3], v["T_map_flu"][int(i)][:3, 3] - hi)))        # to the edge
    out.append((dist, e, inside.mean(), score, q, i))
r = np.array(out)
print("share of the box in the picture | n | >= .25 | >= .12 | median score")
for lo, hi in ((0, .3), (.3, .5), (.5, .7), (.7, .9), (.9, 1.01)):
    m = (r[:, 2] >= lo) & (r[:, 2] < hi); print(f"{lo}-{hi}: {int(m.sum()):3d} {np.mean(r[m, 3] >= .25):.2f} {np.mean(r[m, 3] >= .12):.2f} {np.median(r[m, 3]):.2f}")
print("distance to the edge | n | >= .25 | >= .12 | median share in the picture")
for lo, hi in ((0, .7), (.7, 1.2), (1.2, 2), (2, 3), (3, 4.5), (4.5, 7), (7, 30)):
    m = (r[:, 1] >= lo) & (r[:, 1] < hi)
    if m.any(): print(f"{lo}-{hi} m: {int(m.sum()):3d} {np.mean(r[m, 3] >= .25):.2f} {np.mean(r[m, 3] >= .12):.2f} {np.median(r[m, 2]):.2f}")
near = r[r[:, 1] < 2]
for q in np.unique(near[:, 4]):
    m = near[:, 4] == q; print(names[int(q)][:40], int(m.sum()), "edge", np.round(near[m, 1], 1).tolist(), "share", np.round(near[m, 2], 2).tolist(), "score", np.round(near[m, 3], 2).tolist())
