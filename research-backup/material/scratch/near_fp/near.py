"""How often the real network is wrong or blind in single pictures from close by. Public recording (quadruped), OWLv2."""
import json, sys
from pathlib import Path
import numpy as np
from realtime.geometry import make
from realtime.semantic_memory.depth import R_FLU_RDF, PatchDepth, Sight, Place
from realtime.semantic_memory.objects import ObjectConfig, places_in_map
from realtime.vision.open_vocabulary import Detections
from realtime.benchmarks.semantic_grandtour import QUERIES
from realtime.benchmarks.semantic_objects import ABSENT, outside
out = Path("/home/user/work/semantic_memory/out2")
v, points, o = (np.load(out / f"{k}.npz") for k in ("views", "points", "owlv2"))
truth = json.loads((out / "truth.json").read_text())
phrases = o["phrases"].tolist(); texts = o["texts"]
K = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1]]); cfg = ObjectConfig()
rows, can = [], []
for i in range(len(v["t"])):
    view = Sight(v["T_map_flu"][i] @ make(R_FLU_RDF), K, 32, np.ones((15, 20), bool), v["depth"][i])
    d = PatchDepth(v["depth"][i], v["points"][i], np.zeros((15, 20)), v["spread"][i], v["valid"][i], pixels=view.pixels(points[f"v{i}"]), seen=points[f"v{i}"], focal=320.0)
    f = Detections.unpack(o[f"v{i}"]); eye = view.T_map_view[:3, 3]
    s = f.scores(texts); pl = places_in_map(f, d, cfg=cfg, eye=eye)
    for k, p in enumerate(pl):
        if p is None: continue
        r = float(np.linalg.norm(p.center - eye))
        for q in np.flatnonzero(s[k] >= 0.12):
            b = np.array(truth.get(phrases[q], []), float).reshape(-1, 6)
            right = bool(len(b)) and float(outside(p.center, b).min()) < 0.5
            rows.append((i, float(v["t"][i]), int(q), r, float(s[k, q]), right, *p.center, *eye))
    for q, name in enumerate(phrases):                       # pictures that could show a true one
        for j, b in enumerate(np.array(truth.get(name, []), float).reshape(-1, 6)):
            c = (b[::2] + b[1::2]) / 2; size = float(max(b[1::2] - b[::2]))
            if view.at(c[None], np.array([min(size, 1.0)]))[0] == Place.OPEN: can.append((i, float(v["t"][i]), q, j, float(np.linalg.norm(c - eye)), float(max([s[k, q] for k, p in enumerate(pl) if p is not None and outside(p.center, b[None])[0] < 0.5], default=0.0))))
np.savez(O := "/tmp/claude-0/s/952302915169/scratchpad/near_fp/near.npz", rows=np.array(rows, float), can=np.array(can, float), phrases=np.array(phrases))
print(len(rows), "boxes above 0.12;", len(can), "chances to see a true one")
