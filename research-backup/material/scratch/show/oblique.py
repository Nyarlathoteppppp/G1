import sys, time, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from lib import *
z = np.load(sys.argv[1]); out = sys.argv[2]
xyz, rgb, views, hits = z["xyz"], z["rgb"], z["views"], z["hits"]; voxel = float(z["voxel"])
q = (views >= 1) & (hits >= 2) & (xyz[:, 2] < 1.7) & (xyz[:, 2] > -1.4); xyz, c = xyz[q], linear_to_srgb8(rgb[q])
for name, eye, at, fov, shape in [("a", (-22, -34, 17), (1.0, -17.0, -1.5), 50, (675, 1500)), ("b", (24, -36, 19), (1.5, -17.0, -2), 50, (675, 1500)), ("c", (-8, 9, 13), (4.0, -14.0, -1.5), 60, (675, 1500))]:
    t = time.time(); f, pr = pinhole(shape, fov)
    save(f"{out}/oblique_{name}.png", render(xyz, c, look_at(eye, at), pr, f, shape, voxel, fat=1.15, far=90)[0]); print(name, q.sum(), round(time.time() - t, 1), "s", flush=True)
