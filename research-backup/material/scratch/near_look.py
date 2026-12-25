import sys; sys.path.insert(0, "/home/user/G1")
import numpy as np, cv2
from pathlib import Path
from realtime.sensors.grandtour import GrandTourMission
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
import glob, os
print([ (p.name, len(os.listdir(p))) for p in (m.root/"img").iterdir()])
g = m.group("livox_points")
t = np.array([float(g["time"][i, 0]) * 1e-9 for i in map(int, sys.argv[2:])])
name = "depth_camera_front_upper"
td = m.image_stamps(name)
cams = [p.name for p in (m.root/"img").iterdir() if "hdr" in p.name or "alphasense" in p.name or "color" in p.name]
rows = []
for k, ti in zip(sys.argv[2:], t):
    i = int(np.searchsorted(td, ti + .1)) - 1
    z = cv2.imread(str(m.root / "img" / name / f"{i:06d}.png"), cv2.IMREAD_UNCHANGED).astype(np.float32) * 1e-3
    v = np.uint8(np.clip(z / 4, 0, 1) * 255); c = cv2.applyColorMap(v, cv2.COLORMAP_TURBO); c[z == 0] = 0
    c = c[::-1, ::-1]; tiles = [cv2.resize(c, (640, 362))]
    for cam in cams[:2]:
        s = m.image_stamps(cam); j = int(np.argmin(np.abs(s - ti - .1)))
        p = m.root / "img" / cam / f"{j:06d}.jpeg"
        im = cv2.imread(str(p)) if p.exists() else None
        if im is not None: im = cv2.resize(im, (int(im.shape[1] * 362 / im.shape[0]), 362)); tiles.append(im)
    row = np.hstack(tiles); cv2.putText(row, str(k), (8, 28), 0, 1, (255, 255, 255), 2); rows.append(row)
w = max(r.shape[1] for r in rows); rows = [cv2.copyMakeBorder(r, 0, 0, 0, w - r.shape[1], cv2.BORDER_CONSTANT) for r in rows]
cv2.imwrite(sys.argv[1], np.vstack(rows)); print(cams)
