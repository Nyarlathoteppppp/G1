import sys, numpy as np, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from lib import *
z = np.load(sys.argv[1]); xyz, rgb, views, hits = z["xyz"], z["rgb"], z["views"], z["hits"]; voxel = float(z["voxel"])
tr = z["trajectory"][:, 1:].reshape(-1, 3, 4)[:, :, 3]
print("z", np.percentile(xyz[:, 2], [0.1, 1, 5, 50, 95, 99, 99.9]).round(2), "x", np.percentile(xyz[:, 0], [1, 99]).round(1), "y", np.percentile(xyz[:, 1], [1, 99]).round(1), "walk", tr.min(0).round(1), tr.max(0).round(1), len(tr))
q = (hits >= 2) & (views >= 1) & (xyz[:, 2] < 1.6)
x0, y0 = xyz[q, :2].min(0); s = 28.0                           # pixels per metre
lo, hi = np.percentile(xyz[q, :2], 0.5, axis=0) - 1, np.percentile(xyz[q, :2], 99.5, axis=0) + 1
wh = ((hi - lo) * s).astype(int); print(lo, hi, wh)
im = np.zeros((wh[1], wh[0], 3), np.uint8); im[:] = BG
o = np.argsort(xyz[q, 2]); p = xyz[q][o]; c = linear_to_srgb8(rgb[q][o])
u, v = ((p[:, 0] - lo[0]) * s).astype(int), ((hi[1] - p[:, 1]) * s).astype(int)
ok = (u >= 0) & (u < wh[0]) & (v >= 0) & (v < wh[1]); im[v[ok], u[ok]] = c[ok]
pts = np.column_stack([(tr[:, 0] - lo[0]) * s, (hi[1] - tr[:, 1]) * s]).astype(np.int32)
cv2.polylines(im, [pts], False, (94, 234, 212), 2, cv2.LINE_AA)
cv2.imwrite(sys.argv[2], im[:, :, ::-1])
