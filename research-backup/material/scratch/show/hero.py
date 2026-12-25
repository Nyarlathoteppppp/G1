"""Frames of the growing map of the public recording.   hero.py GROW.pkl OUTDIR INDICES|all[:part/parts]"""
import sys, time
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).parent))
from lib import *
z = {k: v for k, v in np.load(sys.argv[1]).items()}; out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
shots = list(zip(z["t"], z["n"])); way = z["way"].astype(float); t0 = z["pt"][0]; start = np.r_[0, np.cumsum(z["count"])]; voxel = float(z["voxel"])
step = np.r_[0, np.cumsum(np.linalg.norm(np.diff(way[::2, :2], axis=0), axis=1))]
W, H, S = 1200, 560, 1.5                               # drawn 1.5 times larger
shape = (int(H * S), int(W * S))
eye, at, fov = (-26, 6, 26), (0.7, -16.9, -2.4), 47
f, pr = pinhole(shape, fov); T = look_at(eye, at); Ti = np.linalg.inv(T)
part = sys.argv[3]
every = 2
order = list(range(1, len(shots), every)) + ([len(shots) - 1] if (len(shots) - 2) % every else [])
if part.startswith("all"):
    k, n = map(int, part[4:].split("/")) if ":" in part else (0, 1)
    lo, hi = len(order) * k // n, len(order) * (k + 1) // n
    want = set(order[lo:hi])
else:
    want = set(int(i) % len(shots) for i in part.split(","))
blocks = {}
for i, (t, n) in enumerate(shots):
    for j in range(z["first"][i], z["first"][i + 1]):
        blocks[z["key"][j]] = j
    if i not in want:
        continue
    q = np.concatenate([np.arange(start[j], start[j + 1]) for j in blocks.values()])
    xyz, rgb, views = z["xyz"][q] * (voxel / 4), z["rgb"][q].astype(np.float32), z["views"][q]
    total = len(xyz)
    q = (xyz[:, 2] < 1.6) & (xyz[:, 2] > -1.5)
    xyz, rgb, views = xyz[q], rgb[q], views[q]
    bare = views < 1
    s = np.clip((xyz[bare, 2] + 1.2) / 2.8, 0, 1)[:, None]
    rgb[bare] = np.array([20, 44, 59]) * (1 - s) + np.array([52, 86, 104]) * s
    im, depth = render(xyz, rgb, T, pr, f, shape, 0.03, fat=1.2, far=90, largest=5, weight=np.where(bare, 0.02, 1.0))
    im = np.clip(im + 0.5, 0, 255).astype(np.uint8)
    p = way[:n + 1:3] - [0, 0, 0.42]
    c = p @ Ti[:3, :3].T + Ti[:3, 3]; uv = pr(c)
    cv2.polylines(im, [np.round(uv * 16).astype(np.int32)], False, (5, 19, 30), 8, cv2.LINE_AA, 4)
    cv2.polylines(im, [np.round(uv * 16).astype(np.int32)], False, (94, 234, 212), 4, cv2.LINE_AA, 4)
    x, y = np.round(uv[-1]).astype(int)
    cv2.circle(im, (x, y), 13, (5, 19, 30), -1, cv2.LINE_AA); cv2.circle(im, (x, y), 9, (255, 255, 255), -1, cv2.LINE_AA)
    im = cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA)
    np.savez(out / f"{i:03d}.npz", im=im, t=t - t0, way=step[min(n // 2, len(step) - 1)], total=total, k=z["image"][n])
    print(i, round(t - t0, 1), total, flush=True)
