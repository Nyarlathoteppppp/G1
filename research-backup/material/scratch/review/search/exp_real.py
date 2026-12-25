"""The real network on the public recording (outputs stored earlier by the project): would `_check` confirm the right thing from close by?
Reads /home/user/work/semantic_memory/out only."""
import json
from pathlib import Path

import numpy as np

from realtime.benchmarks.semantic_grandtour import QUERIES
from realtime.geometry import inv, make, transform
from realtime.runtime.search import SearchConfig
from realtime.semantic_memory.depth import R_FLU_RDF, PatchDepth
from realtime.semantic_memory.objects import ObjectMap, places_in_map
from realtime.vision.open_vocabulary import Detections

out = Path("/home/user/work/semantic_memory/out")
v, c, o = np.load(out / "views.npz"), np.load(out / "corrections.npz"), np.load(out / "owlv2.npz")
truth = json.loads((out / "truth.json").read_text())
texts = dict(zip(o["phrases"].tolist(), o["texts"]))
corrections = [c[k] for k in sorted(c.files)]
K = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1]])
m, done, log = ObjectMap(), 0, []
sims = []
for i in range(len(v["t"])):
    if f"v{i}" not in o.files:
        continue
    for k in range(done, int(v["events"][i])):
        m.reanchor(corrections[k])
    done = int(v["events"][i])
    d = PatchDepth(v["depth"][i], v["points"][i], np.zeros((15, 20)), v["spread"][i], v["valid"][i])
    f = Detections.unpack(o[f"v{i}"])
    places = places_in_map(f, d, 32, cfg=m.cfg)
    before = {int(a): b.copy() for a, b in zip(m.id, m.vector)}
    ids = m.add(float(v["t"][i]), f, places, int(v["keyframe"][i]))
    for a, vec in zip(ids, f.vectors):
        if int(a) in before:
            sims.append(float(before[int(a)] @ vec / np.linalg.norm(before[int(a)])))
    T = v["T_map_flu"][i] @ make(R_FLU_RDF)
    q = transform(inv(T), m.position)
    z = np.maximum(q[:, 2], 1e-3)
    row, col = np.floor((K[1, 1] * q[:, 1] / z + K[1, 2] + 0.5) / 32).astype(int), np.floor((K[0, 0] * q[:, 0] / z + K[0, 2] + 0.5) / 32).astype(int)
    inside = (q[:, 2] > 0.5) & (row >= 1) & (col >= 1) & (row < 14) & (col < 19)
    view = {}
    for k in np.flatnonzero(inside):
        depth = d.depth[row[k] - 1:row[k] + 2, col[k] - 1:col[k] + 2]
        ok = np.isfinite(depth)
        view[int(m.id[k])] = (float(np.linalg.norm(q[k])), bool(ok.any() and np.abs(depth[ok] - z[k]).min() < 0.5 + 0.5 * m.size[k]))
    pos = {int(a): p.copy() for a, p in zip(m.id, m.position)}
    log.append((i, ids, places, f, view, pos))
for k in range(done, len(corrections)):
    m.reanchor(corrections[k])
print("vectors of a thing against its entry: cosine percentiles 5/25/50/75", np.percentile(sims, [5, 25, 50, 75]).round(3))

cfg = SearchConfig()
for name in QUERIES:
    boxes = np.array(truth.get(name, []), float).reshape(-1, 6)
    if not len(boxes):
        continue
    text = texts[name]
    best = m.query(text, limit=5)
    right = [b for b in best if np.linalg.norm(np.maximum(0, np.maximum(boxes[:, ::2] - b.position, b.position - boxes[:, 1::2])), axis=1).min() < 0.3]
    if not right:
        print(f"{name[:44]:44s} not among the first five")
        continue
    b = right[0]
    reach = 0.5 + 0.5 * min(b.size, 2.0)
    rows = []
    for i, ids, places, f, view, pos in log:
        if b.index not in view or not view[b.index][1]:
            continue
        dist = view[b.index][0]
        P = np.array([np.full(3, np.nan) if p is None else p.center for p in places]).reshape(-1, 3)
        near = np.linalg.norm(P - pos[b.index], axis=1) < reach
        s = float(f.scores(text)[near, 0].max()) if near.any() else 0.0
        rows.append((dist, s))
    rows = np.array(rows).reshape(-1, 2)
    close = rows[rows[:, 0] < 2.5 + 0.5 * min(b.size, 2.0)]
    yes = close[:, 1] >= cfg.confirm if len(close) else np.zeros(0, bool)
    p = yes.mean() if len(yes) else np.nan
    # chance that 4 pictures without it come before 2 with it, for independent pictures
    fail = (1 - p) ** 4 * (1 + 4 * p) if len(yes) else np.nan
    print(f"{name[:44]:44s} entry score {b.score:.2f} ({b.views} views, {b.size:.1f} m), accept >= {cfg.accept}: {'yes' if b.score >= cfg.accept else 'NO'}; {len(close)} pictures from close by, score p50 {np.median(close[:, 1]) if len(close) else np.nan:.2f}, >= {cfg.confirm}: {p:.0%}; check would refuse it with p = {fail:.0%}")

print("\nentries of the real object map with at least two views, by score for a phrase:")
two = m.views >= 2
for name in list(texts):
    s = m.scores(texts[name])[two]
    print(f"   {name[:50]:50s} >= 0.25: {int((s >= 0.25).sum()):3d}   0.12 ... 0.25: {int(((s >= 0.12) & (s < 0.25)).sum()):3d}")
