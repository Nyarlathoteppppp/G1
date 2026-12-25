"""Scores of the real network (outputs stored earlier by the project, public recording) for things that exist, by distance, against the thresholds of the search.
A picture counts when the entry of the right thing is inside it and the LiDAR depth there agrees (so it is not hidden)."""
import json
from pathlib import Path

import numpy as np

from realtime.benchmarks.semantic_grandtour import QUERIES
from realtime.geometry import inv, make, transform
from realtime.runtime.search import SearchConfig
from realtime.semantic_memory.depth import R_FLU_RDF, PatchDepth
from realtime.semantic_memory.objects import ObjectMap, places_in_map
from realtime.simulation.detector import SimDetector, word_vector
from realtime.vision.open_vocabulary import Detections

out = Path("/home/user/work/semantic_memory/out")
v, c, o = np.load(out / "views.npz"), np.load(out / "corrections.npz"), np.load(out / "owlv2.npz")
truth = json.loads((out / "truth.json").read_text())
texts = dict(zip(o["phrases"].tolist(), o["texts"]))
corrections = [c[k] for k in sorted(c.files)]
K = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1]])
# final map -> frame of picture i: apply the remaining corrections to nothing, use the truth boxes in the final map and the final poses
events = v["events"]
m, done, frames = ObjectMap(), 0, []
poses = []
for i in range(len(v["t"])):
    if f"v{i}" not in o.files:
        continue
    for k in range(done, int(events[i])):
        m.reanchor(corrections[k])
    done = int(events[i])
    d = PatchDepth(v["depth"][i], v["points"][i], np.zeros((15, 20)), v["spread"][i], v["valid"][i])
    f = Detections.unpack(o[f"v{i}"])
    places = places_in_map(f, d, 32, cfg=m.cfg)
    ids = m.add(float(v["t"][i]), f, places, int(v["keyframe"][i]))
    # correction of this keyframe from now to the end of the recording
    T = np.eye(4)
    for k in range(done, len(corrections)):
        if int(v["keyframe"][i]) < len(corrections[k]):
            T = corrections[k][int(v["keyframe"][i])] @ T
    frames.append((i, T, places, f, d))
cfg = SearchConfig()
print("simulated detector: score of the right word", round(float(Detections(np.zeros((1, 4)), np.ones(1), word_vector("cup")[None], np.full(1, SimDetector.shift), np.full(1, SimDetector.scale)).scores(word_vector("cup"))[0, 0]), 2),
      "| thresholds: accept", cfg.accept, "confirm", cfg.confirm, "doubtful", cfg.doubtful)
for name in QUERIES:
    boxes = np.array(truth.get(name, []), float).reshape(-1, 6)
    if not len(boxes):
        continue
    text, rows = texts[name], []
    for i, T, places, f, d in frames:
        P = np.array([np.full(3, np.nan) if p is None else p.center for p in places]).reshape(-1, 3)
        P = transform(T, P)
        cam = (T @ v["T_map_flu"][i] @ make(R_FLU_RDF))
        s = f.scores(text)[:, 0]
        for b in boxes:
            q = transform(inv(cam), np.array([(b[::2] + b[1::2]) / 2]))[0]
            if q[2] < 0.5:
                continue
            col, row = K[0, 0] * q[0] / q[2] + K[0, 2], K[1, 1] * q[1] / q[2] + K[1, 2]
            if not (32 <= col < 608 and 32 <= row < 448):
                continue
            near = (np.linalg.norm(np.maximum(0, np.maximum(b[::2] - P, P - b[1::2])), axis=1) < 0.5)
            if near.any():                                   # something was located on it, so it is not hidden
                rows.append((float(np.hypot(q[0], q[2])), float(s[near].max())))
    rows = np.array(rows).reshape(-1, 2)
    text_ = []
    for lo, hi in ((0, 2.5), (2.5, 4), (4, 8)):
        r = rows[(rows[:, 0] >= lo) & (rows[:, 0] < hi), 1]
        text_.append(f"{lo}-{hi} m: {len(r):2d} pictures, p50 {np.median(r) if len(r) else np.nan:.2f}, >= 0.25: {int((r >= cfg.confirm).sum()):2d}")
    print(f"{name[:50]:50s} " + " | ".join(text_))
