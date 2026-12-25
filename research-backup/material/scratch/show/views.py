import sys, time, numpy as np, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from lib import *
z = np.load(sys.argv[1]); out = sys.argv[2]
xyz, rgb, views, hits = z["xyz"], z["rgb"], z["views"], z["hits"]; way = z["trajectory"][:, 1:].reshape(-1, 3, 4)[:, :, 3]
q = (hits >= 2) & (xyz[:, 2] < 1.6) & (xyz[:, 2] > -1.5); xyz, c, v = xyz[q], linear_to_srgb8(rgb[q]).astype(np.float32), views[q]
bare = v < 1; s = np.clip((xyz[bare, 2] + 1.2) / 2.8, 0, 1)[:, None]; c[bare] = np.array([20, 44, 59]) * (1 - s) + np.array([52, 86, 104]) * s
w = np.where(bare, 0.02, 1.0)
for name, eye, at, fov, shape in [("d", (27, -40, 27), (2.6, -17.5, -2.6), 48, (560, 1200)), ("e", (-26, 6, 26), (0.5, -16.0, -3), 48, (560, 1200)), ("f", (-30, -32, 27), (1.5, -17.5, -3.5), 50, (560, 1200))]:
    f, pr = pinhole(shape, fov); T = look_at(eye, at); Ti = np.linalg.inv(T)
    im = np.clip(render(xyz, c, T, pr, f, shape, 0.03, fat=1.2, far=90, weight=w)[0], 0, 255).astype(np.uint8)
    p = way[::3] - [0, 0, 0.42]; uv = pr(p @ Ti[:3, :3].T + Ti[:3, 3])
    cv2.polylines(im, [np.round(uv * 16).astype(np.int32)], False, (5, 19, 30), 6, cv2.LINE_AA, 4); cv2.polylines(im, [np.round(uv * 16).astype(np.int32)], False, (94, 234, 212), 3, cv2.LINE_AA, 4)
    cv2.imwrite(f"{out}/view_{name}.png", im[:, :, ::-1]); print(name, flush=True)
