import sys, time, numpy as np, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from lib import *
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import core_camera, scaled
z = np.load(sys.argv[1]); out = sys.argv[2]; ks = [int(k) for k in sys.argv[3].split(",")]; what = sys.argv[4]; factor = float(sys.argv[5]); poses = np.load(sys.argv[6]) if len(sys.argv) > 6 else None
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23"); full = m.camera("hdr_front"); cam = scaled(full, factor); core = core_camera(cam)
xyz, rgb, views, hits, voxel = z["xyz"], z["rgb"], z["views"], z["hits"], float(z["voxel"])
for k in ks:
    q = z if poses is None else poses; T = q["held_T"][int(np.flatnonzero(q["held_k"] == k)[0])]
    near = np.linalg.norm(xyz - T[:3, 3], axis=1) < 25
    pr = lambda p: np.asarray(core.project(p))[:, :2]
    a = dict(T=T, project=pr, f=cam.K[0, 0], shape=(cam.height, cam.width), voxel=voxel)
    if "p" in what:
        save(f"{out}/{k}_photo.png", cv2.resize(m.image("hdr_front", k, full).image, (cam.width, cam.height), interpolation=cv2.INTER_AREA)[:, :, ::-1])
    if "l" in what:
        q = near & (hits >= 2); save(f"{out}/{k}_lidar.png", render(xyz[q], tint(xyz[q], normals(xyz[q]), T[:3, 3]), **a)[0])
    if "c" in what:
        q = near & (views >= 1); t = time.time(); save(f"{out}/{k}_color.png", render(xyz[q], linear_to_srgb8(rgb[q]), **a)[0]); print(k, q.sum(), round(time.time() - t, 1), "s", flush=True)
