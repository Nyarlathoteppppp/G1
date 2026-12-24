"""What it costs a model on another machine that its pictures arrive as JPEG, see `vision/remote.py`.

    python -m realtime.benchmarks.picture_quality planner PICTURES --model DIR      # graphs of vision/export_onnx.py
    python -m realtime.benchmarks.picture_quality detector PICTURES --model DIR     # OWLv2 weights, needs PyTorch

PICTURES is a directory with images of a real camera. They are reduced to 640 x 480 first, which also removes the traces of the
compression they were stored with. Every picture is then given to the model as it is and as JPEG of several qualities.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from realtime.vision.remote import packed, unpacked

SIZE = 640, 480
PHRASES = ["car", "motorcycle", "wheel", "fire extinguisher", "door", "person", "chair", "bench", "sign", "tripod", "window", "lamp"]


def pictures(directory: str, n: int) -> list[np.ndarray]:
    files = sorted(p for p in Path(directory).iterdir() if p.suffix in (".jpg", ".jpeg", ".png"))
    out = []
    for f in [files[i] for i in np.linspace(0, len(files) - 1, n).astype(int)]:
        a = cv2.imread(str(f))
        s = max(SIZE[0] / a.shape[1], SIZE[1] / a.shape[0])
        a = cv2.resize(a, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        y, x = (a.shape[0] - SIZE[1]) // 2, (a.shape[1] - SIZE[0]) // 2
        out.append(a[y:y + SIZE[1], x:x + SIZE[0]].copy())
    return out


def planner(model: str, threads: int):
    """Returns the ten waypoints for a straight route, and how two answers differ [mm]."""
    from realtime.sensors.types import CameraModel
    from realtime.vision.lingbot_local import R_FLU_OPTICAL, LingBotLocalPlanner, exported

    f = SIZE[0] / 2                                                   # 90 degrees, so that the virtual camera is the real one
    cam = CameraModel("picture", *SIZE, np.array([[f, 0, (SIZE[0] - 1) / 2], [0, f, (SIZE[1] - 1) / 2], [0, 0, 1.0]]))
    T = np.eye(4)
    T[:3, :3], T[2, 3] = R_FLU_OPTICAL, 1.2
    p, route = LingBotLocalPlanner(exported(model, threads), cam, T), np.column_stack([np.linspace(0, 4, 21), np.zeros(21)])

    def ask(image):
        p.reset()
        return p.predict(image, 1.0, np.eye(4), route).path.points_body[:, :2]

    def compare(a, b):
        d = np.linalg.norm(a - b, axis=1) * 1e3
        return {"largest_mm": d.max(), "last_mm": d[-1]}
    return ask, compare


def detector(model: str, threads: int):
    """Returns the best score of every phrase, and how two answers differ."""
    from realtime.vision.open_vocabulary import Owlv2

    net = Owlv2(model, threads)
    texts = net.texts(PHRASES)

    def ask(image):
        s = net.detect(image).scores(texts)
        return s.max(0) if len(s) else np.zeros(len(PHRASES))

    def compare(a, b):
        d, seen = np.abs(a - b), np.maximum(a, b) >= 0.12             # SearchConfig.doubtful
        return {"score": list(d[seen]), "other_side_of_0.25": int(((a >= 0.25) != (b >= 0.25)).sum()), "phrases_seen": int(seen.sum())}
    return ask, compare


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=["planner", "detector"])
    ap.add_argument("pictures")
    ap.add_argument("--model", required=True)
    ap.add_argument("--runs", type=int, default=20, help="pictures, spread evenly over the directory")
    ap.add_argument("--quality", type=int, nargs="+", default=[70, 80, 90, 95])
    ap.add_argument("--threads", type=int, default=2)
    a = ap.parse_args(argv)
    ask, compare = {"planner": planner, "detector": detector}[a.kind](a.model, a.threads)
    rows = {q: [] for q in a.quality}
    for image in pictures(a.pictures, a.runs):
        plain = ask(image)
        for q in a.quality:
            t0 = time.perf_counter()
            data = packed({}, image, q)
            t1 = time.perf_counter()
            back = unpacked(data)[1]
            rows[q].append({"kB": data.nbytes / 1e3, "encode_ms": (t1 - t0) * 1e3, "decode_ms": (time.perf_counter() - t1) * 1e3, **compare(plain, ask(back))})
    for q, r in rows.items():
        out = {"quality": q, "pictures": len(r)}
        for k in r[0]:
            v = np.concatenate([np.ravel(x[k]) for x in r])
            out[k] = int(v.sum()) if v.dtype.kind == "i" else [round(float(x), 3) for x in np.percentile(v, [50, 95, 100])] if len(v) else None
        print(json.dumps(out), flush=True)


if __name__ == "__main__":
    main()
