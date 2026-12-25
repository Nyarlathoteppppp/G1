"""Estimates the thickness of the barrier rope in the public museum recording from photo 440 and the LiDAR map."""
import sys, numpy as np, cv2
sys.path.insert(0, "/home/user/G1")
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import core_camera
S = "/tmp/claude-0/s/952302915169/scratchpad/show/"
OUT = "/tmp/claude-0/s/952302915169/scratchpad/pub_review/numbers_zh/"
z = np.load(S + "close.npz"); m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
cam = m.camera("hdr_front"); core = core_camera(cam)
k = 440; T = z["held_T"][int(np.flatnonzero(z["held_k"] == k)[0])]
xyz, hits = z["xyz"].astype(float), z["hits"]
print("K", cam.K[0, 0], cam.K[1, 1], cam.K[0, 2], cam.K[1, 2], "D", cam.D if hasattr(cam, "D") else None, cam.width, cam.height)
pc = (xyz - T[:3, 3]) @ T[:3, :3]
px = np.asarray(core.project(xyz - 0 * xyz)) if False else None
import inspect
print([n for n in dir(core) if not n.startswith("_")])
# signature: closeup.py calls core.project(p) through render(); find out which frame it expects
uv = np.asarray(core.project(pc))
print(uv.shape, uv[:3])
near = (pc[:, 2] > 0.5) & (pc[:, 2] < 4.0)
h = xyz[:, 2] + 0.94
sel = near & (h > 0.30) & (h < 0.75)
u, v = uv[:, 0], uv[:, 1]
inside = sel & (u > 0) & (u < cam.width) & (v > 0) & (v < cam.height)
img = m.image("hdr_front", k, cam).image.copy()
print("candidates", inside.sum())
col = cv2.applyColorMap(np.clip((pc[inside, 2] - 0.5) / 3.5 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)[:, 0]
vis = img[:, :, ::-1].copy()
for (a, b), c in zip(uv[inside][:, :2].astype(int), col):
    cv2.circle(vis, (int(a), int(b)), 3, [int(x) for x in c], -1)
cv2.imwrite(OUT + "rope_points.png", vis[int(cam.height * .45):int(cam.height * .95), 0:int(cam.width * .75)])
np.savez(OUT + "rope_pts.npz", uv=uv[inside][:, :2], z=pc[inside, 2], h=h[inside], hits=hits[inside], p=pc[inside])
