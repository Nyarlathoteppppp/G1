"""Object map searchable by words, on the data and questions of `semantic_grandtour`.

    W=/home/user/work/semantic_memory/out
    python -I -m realtime.benchmarks.semantic_grandtour views MISSION $W        # once: odometry, map, patch depth
    python -I -m realtime.benchmarks.semantic_objects detect $W --weights OWLV2 # needs PyTorch and Transformers
    python -I -m realtime.benchmarks.semantic_objects score $W                  # against the hand-marked boxes

Same recording, LiDAR depth, loop corrections and truth as for the LingBot-Navi global model, but all views of the recording;
the memory of that model was built from about half of them.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import numpy as np

from .semantic_grandtour import QUERIES, percentiles

# Things that are certainly not in the museum, to see how often the robot would walk to something wrong.
ABSENT = ["bed", "toilet", "washing machine", "piano", "horse", "swimming pool", "refrigerator", "sailing boat", "traffic light", "kitchen sink",
          "hospital wheelchair", "Christmas tree"]


def detect(a) -> None:
    import cv2

    from realtime.vision.open_vocabulary import COLUMNS, Owlv2

    out = Path(a.work)
    n = len(np.load(out / "views.npz")["t"])
    net = Owlv2(a.weights, threads=a.threads, top=a.top)
    parts, ms = {}, []
    store = out / "owlv2.npz"
    if store.exists():
        z = np.load(store)
        parts = {int(k[1:]): z[k] for k in z.files if k[0] == "v"}
    order = list(range(0, n, 2)) + list(range(1, n, 2))      # every second view first, so that a part is already usable
    for c, i in enumerate(k for k in order if k not in parts):
        im = cv2.imread(str(out / "views" / f"{i:04d}.png"))
        t0 = time.perf_counter()
        parts[i] = net.detect(im).pack()
        ms.append(1e3 * (time.perf_counter() - t0))
        if c % 20 == 19:
            _write(store, parts, net)
            print(len(parts), percentiles(ms), flush=True)
    _write(store, parts, net)
    print(json.dumps(dict(views=len(parts), detect_ms=percentiles(ms) if ms else None, columns=COLUMNS)))


def _write(store: Path, parts: dict, net) -> None:
    phrases = QUERIES + ABSENT
    tmp = store.with_suffix(".tmp.npz")
    np.savez(tmp, phrases=np.array(phrases), texts=net.texts(phrases), **{f"v{k}": v for k, v in parts.items()})
    os.replace(tmp, store)


def build(a, config=None):
    """The object map after the recording, as the robot would have built it."""
    from realtime.geometry import make
    from realtime.semantic_memory.depth import R_FLU_RDF, PatchDepth, Sight
    from realtime.semantic_memory.objects import ObjectMap, places_in_map
    from realtime.vision.open_vocabulary import Detections

    out = Path(a.work)
    v, points, c, o = (np.load(out / f"{k}.npz") for k in ("views", "points", "corrections", "owlv2"))
    corrections = [c[k] for k in sorted(c.files)]
    m, done, ms = ObjectMap(config), 0, []
    K = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1]])       # `ViewConfig`: 640 x 480, 90 degrees
    for i in range(0, len(v["t"]), a.stride):
        if f"v{i}" not in o.files:
            continue
        for k in range(done, int(v["events"][i])):
            m.reanchor(corrections[k])
        done = int(v["events"][i])
        view = Sight(v["T_map_flu"][i] @ make(R_FLU_RDF), K, 32, np.ones((15, 20), bool), v["depth"][i])
        d = PatchDepth(v["depth"][i], v["points"][i], np.zeros((15, 20)), v["spread"][i], v["valid"][i], pixels=view.pixels(points[f"v{i}"]), seen=points[f"v{i}"], focal=K[0, 0])
        f = Detections.unpack(o[f"v{i}"])
        t0 = time.perf_counter()
        ids = m.add(float(v["t"][i]), f, places_in_map(f, d, cfg=m.cfg, eye=view.T_map_view[:3, 3]), int(v["keyframe"][i]))
        m.note_missing(ids, view, f)
        ms.append(1e3 * (time.perf_counter() - t0))
    for k in range(done, len(corrections)):
        m.reanchor(corrections[k])
    return m, dict(zip(o["phrases"].tolist(), o["texts"])), ms


def outside(p: np.ndarray, boxes: np.ndarray) -> np.ndarray:
    """Distance of a point to every box."""
    return np.linalg.norm(np.maximum(0, np.maximum(boxes[:, ::2] - p, p - boxes[:, 1::2])), axis=1)


def score(a) -> None:
    out = Path(a.work)
    truth = json.loads((out / "truth.json").read_text())
    m, texts, ms = build(a)
    print(json.dumps(dict(things=len(m), missing=int(m.missing.sum()), seen_twice=int((m.views > 1).sum()), kb=round(m.nbytes / 1e3), add_ms=percentiles(ms))))
    hit = 0
    for q in QUERIES + [x for x in ABSENT if x not in QUERIES]:
        t0 = time.perf_counter()
        best = m.query(texts[q], min_views=a.min_views, limit=3)
        dt = 1e3 * (time.perf_counter() - t0)
        boxes = np.array(truth.get(q, []), float).reshape(-1, 6)
        row = dict(query=q, present=len(boxes), score=[round(b.score, 3) for b in best], views=[b.views for b in best], query_ms=round(dt, 2),
                   position=[np.round(b.position, 2).tolist() for b in best])
        if len(boxes):
            row["to_box_m"] = [round(float(outside(b.position, boxes).min()), 2) for b in best]
            hit += bool(best) and row["to_box_m"][0] < 0.3
        print(json.dumps(row, ensure_ascii=False))
    print(json.dumps(dict(hits=hit, of=sum(1 for q in QUERIES if truth.get(q)))))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="stage", required=True)
    p = sub.add_parser("detect")
    p.add_argument("work")
    p.add_argument("--weights", required=True)
    p.add_argument("--threads", type=int, default=2)
    p.add_argument("--top", type=int, default=32)
    p = sub.add_parser("score")
    p.add_argument("work")
    p.add_argument("--stride", type=int, default=1, help="use every n-th view")
    p.add_argument("--min-views", type=int, default=2)
    a = ap.parse_args()
    dict(detect=detect, score=score)[a.stage](a)


if __name__ == "__main__":
    main()
