import time, sys, cProfile, pstats
import numpy as np
from pathlib import Path
sys.path.insert(0, "/home/user/G1")
from realtime.geometry import make
from realtime.semantic_memory.depth import R_FLU_RDF, PatchDepth, Sight
from realtime.semantic_memory.objects import ObjectMap, places_in_map
from realtime.vision.open_vocabulary import Detections
out = Path("/home/user/work/semantic_memory/out2")
v, points, o = (np.load(out / f"{k}.npz") for k in ("views", "points", "owlv2"))
V = {k: v[k] for k in ("T_map_flu", "depth", "points", "spread", "valid", "t", "keyframe")}
K = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1]])
m, T = ObjectMap(), {"places": [], "add": [], "missing": []}
n, boxes = [], []
pr = cProfile.Profile()
for i in range(0, 120):
    view = Sight(V["T_map_flu"][i] @ make(R_FLU_RDF), K, 32, np.ones((15, 20), bool), V["depth"][i])
    p = points[f"v{i}"]
    d = PatchDepth(V["depth"][i], V["points"][i], np.zeros((15, 20)), V["spread"][i], V["valid"][i], pixels=view.pixels(p), seen=p, focal=K[0, 0])
    f = Detections.unpack(o[f"v{i}"])
    n.append(len(p)); boxes.append(len(f.boxes))
    if i >= 80: pr.enable()
    a = time.process_time(); q = places_in_map(f, d, cfg=m.cfg, eye=view.T_map_view[:3, 3])
    b = time.process_time(); ids = m.add(float(V["t"][i]), f, q, int(V["keyframe"][i]))
    c = time.process_time(); m.note_missing(ids, view, f); e = time.process_time()
    pr.disable()
    T["places"].append(1e3 * (b - a)), T["add"].append(1e3 * (c - b)), T["missing"].append(1e3 * (e - c))
print("points per view p50", np.median(n), "max", max(n), "boxes p50", np.median(boxes), "things", len(m))
for k, x in T.items(): print(k, "CPU ms p50/p95/max", np.percentile(x[-40:], [50, 95, 100]).round(1))
pstats.Stats(pr).sort_stats("tottime").print_stats(12)
