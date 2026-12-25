import sys, time
import numpy as np
from pathlib import Path
sys.path.insert(0, "/home/user/G1")
from realtime.geometry import make
from realtime.semantic_memory.depth import R_FLU_RDF, PatchDepth, Sight
from realtime.semantic_memory.objects import places_in_map, locate
from realtime.vision.open_vocabulary import Detections
out = Path("/home/user/work/semantic_memory/out2")
v, points, o = (np.load(out / f"{k}.npz") for k in ("views", "points", "owlv2"))
V = {k: v[k] for k in ("T_map_flu", "depth", "points", "spread", "valid")}
K = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1]])
n = worst = 0; ms, none = [], 0
for i in range(0, 341, 4):
    view = Sight(V["T_map_flu"][i] @ make(R_FLU_RDF), K, 32, np.ones((15, 20), bool), V["depth"][i]); p = points[f"v{i}"]
    d = PatchDepth(V["depth"][i], V["points"][i], np.zeros((15, 20)), V["spread"][i], V["valid"][i], pixels=view.pixels(p), seen=p, focal=K[0, 0])
    f = Detections.unpack(o[f"v{i}"])
    a = [locate(d, b) for b in f.boxes]
    t = time.process_time(); q = places_in_map(f, d); ms.append(1e3 * (time.process_time() - t))
    for x, y in zip(a, q):
        assert (x is None) == (y is None); n += 1; none += x is None
        if x is not None: worst = max(worst, np.abs(x.center - y.center).max(), abs(x.size - y.size), abs(x.distance - y.distance))
print("boxes", n, "without place", none, "largest difference", worst, "CPU ms per picture p50/p95/max", np.percentile(ms, [50, 95, 100]).round(1))
