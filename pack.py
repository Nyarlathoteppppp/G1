# /// script
# requires-python = ">=3.12"
# dependencies = ["numpy"]
# ///
"""Convert this MID-360 static scan into interleaved int16 XYZI for WebGL."""

import sys
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parent
imu = np.fromfile(root / "imu.bin", "u1").reshape(-1, 60)
acc = imu[:, 36:].copy().view("<f4")[:, 3:]
up = acc.mean(axis=0)
up /= np.linalg.norm(up)
right = np.cross([0, 1, 0], up)
right /= np.linalg.norm(right)
axes = np.stack([right, np.cross(up, right), up], axis=1)

frames = np.fromfile(root / "cloud.bin", "u1").reshape(-1, 1380)
p = frames[:, 36:].copy().view("<i4,<i4,<i4,u1,u1").ravel()
xyz = np.stack([p[k] for k in ["f0", "f1", "f2"]], axis=1).astype("f") * 0.001
ok = np.linalg.norm(xyz, axis=1) > 0.1
coords = xyz[ok] @ axes

coords[:, 2] += float(sys.argv[1])  # estimated floor offset, metres
out = np.empty((len(coords), 4), dtype="<i2")
out[:, :3] = np.rint(1000 * coords)
out[:, 3] = p["f3"][ok]
with (root / "cloud.dat").open("xb") as stream:
    out.tofile(stream)
for block in (out, out[(out[:, 2] > 200) & (out[:, 2] < 2000)]):
    percent = [0, 1, 5, 10, 25, 50, 75, 90, 95, 99, 100]
    print(len(block))
    print(np.column_stack([percent, np.percentile(block, percent, axis=0)]))
