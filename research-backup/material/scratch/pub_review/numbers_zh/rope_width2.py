"""Estimates the thickness of the barrier rope from photo 440 and the LiDAR points on the rope."""
import sys, numpy as np, cv2
sys.path.insert(0, "/home/user/G1")
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import core_camera
S = "/tmp/claude-0/s/952302915169/scratchpad/show/"; OUT = "/tmp/claude-0/s/952302915169/scratchpad/pub_review/numbers_zh/"
z = np.load(S + "close.npz"); m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
cam = m.camera("hdr_front"); core = core_camera(cam); k = 440
T = z["held_T"][int(np.flatnonzero(z["held_k"] == k)[0])]; xyz, hits = z["xyz"].astype(float), z["hits"]
Ti = np.linalg.inv(T); p = (xyz @ Ti[:3, :3].T + Ti[:3, 3]).astype(np.float32); r = np.linalg.norm(p, axis=1)
ok = (p[:, 2] > 0.3) & (r < 6); xyz, p, r, hits = xyz[ok], p[ok], r[ok], hits[ok]
uv = np.asarray(core.project(p)); f = np.isfinite(uv).all(1) & (uv[:, 0] > 0) & (uv[:, 0] < cam.width) & (uv[:, 1] > 0) & (uv[:, 1] < cam.height)
xyz, p, r, uv, hits = xyz[f], p[f], r[f], uv[f], hits[f]
print("camera position", T[:3, 3].round(2), "points in view", len(uv))
g = cv2.cvtColor(m.image("hdr_front", k, cam).image, cv2.COLOR_RGB2GRAY)
print("image", g.shape)
# the rope in the full picture: crop offset v0 = 576; follow it between u = 130 and 560 (over the plain orange body)
v0 = int(cam.height * .45)
rows = []
for u in range(150, 560, 10):
    c0 = v0 + 285 + (u - 65) * (330 - 285) / (585 - 65)       # straight guess between two points read off the crop
    a = g[int(c0) - 30:int(c0) + 31, u - 1:u + 2].mean(1).astype(float); base = np.median(np.r_[a[:12], a[-12:]])
    j = np.argmin(a[12:49]) + 12; depth = base - a[j]; half = base - depth / 2
    lo, hi = j, j
    while lo > 0 and a[lo] < half: lo -= 1
    while hi < 60 and a[hi] < half: hi += 1
    e0 = lo + (a[lo] - half) / (a[lo] - a[lo + 1]); e1 = hi - (a[hi] - half) / (a[hi] - a[hi - 1])
    rows.append((u, int(c0) - 30 + j, base, a[j], e1 - e0))
rows = np.array(rows); print(np.round(rows[::4], 1))
# LiDAR points on the rope: within 12 px of the line and clearly nearer than the car behind it
line = np.interp(uv[:, 0], rows[:, 0], rows[:, 1], left=np.nan, right=np.nan); q = np.abs(uv[:, 1] - line) < 10
rr = p[q, 2]; print("depths near the line", np.histogram(rr, bins=np.arange(0.5, 5.1, 0.1)))
np.savez(OUT + "rope_line.npz", rows=rows, uv=uv[q], p=p[q], xyz=xyz[q], hits=hits[q], fx=cam.K[0, 0])
