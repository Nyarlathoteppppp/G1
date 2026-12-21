"""Compare two estimated camera tracks in a common visual frame. No metric ground truth."""

from pathlib import Path

import numpy as np

root = Path.cwd()
out = root / "Map2" / "cpu_result"


def rows(p):
    with p.open() as f:
        for line in f:
            if not line.startswith("#"):
                yield line.split()


def poses(p):
    result = {}
    lines = rows(p / "images.txt")
    for r in lines:
        next(lines)
        w, x, y, z = map(float, r[1:5])
        R = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        result[r[9]] = (-R.T @ np.array(r[5:8], float), R)
    return result


n, path, cams = max(
    (
        (len(c), p, c)
        for p in (root / "sparse").glob("*/")
        if (p / "images.txt").exists()
        for c in [poses(p)]
    ),
    key=lambda v: v[0],
)
files = sorted(out.glob("*.npz"))
poses = []
ds = []
seen = []
for f in files:
    with np.load(f) as z:
        poses.extend(z["poses_c2w"])
        seen.extend(z["raw_indices"])
        ds.append(np.mean(z["depth"] > 0))
assert seen == list(range(len(poses)))
T = np.asarray(poses)
R = T[:, :3, :3]
t = T[:, :3, 3]
ids = np.array([i for i in range(len(T)) if f"{i + 1:04d}.jpg" in cams])
print(
    "frames",
    len(t),
    "overlap",
    len(ids),
    "min positive depth fraction",
    min(ds),
    "max rotation det error",
    np.abs(np.linalg.det(R) - 1).max(),
)
C = np.stack([cams[f"{i + 1:04d}.jpg"][0] for i in ids])
B = np.stack([cams[f"{i + 1:04d}.jpg"][1].T for i in ids])
X = t[ids]
tr = ids < 53
x = X[tr]
y = C[tr]
x0 = x - x.mean(0)
y0 = y - y.mean(0)
U, sv, Vt = np.linalg.svd(x0.T @ y0)
H = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
s = (y0 * (x0 @ H)).sum() / (x0**2).sum()
aligned = s * (t - x.mean(0)) @ H + y.mean(0)
dist = np.linalg.norm(aligned[ids] - C, axis=1)
span = np.linalg.norm(y[:, None] - y[None], axis=-1).max()
angles = np.degrees(
    np.arccos(
        np.clip(
            (np.trace(B.transpose(0, 2, 1) @ H.T @ R[ids], axis1=1, axis2=2) - 1) * 0.5,
            -1,
            1,
        )
    )
)
for label, m in [("0–10.4 s fit", tr), ("13–13.4 s holdout", ~tr)]:
    if m.any():
        print(
            label,
            "n",
            m.sum(),
            "position mismatch % of baseline span median/max",
            np.median(dist[m]) / span * 100,
            dist[m].max() / span * 100,
            "rotation mismatch deg median/max",
            np.median(angles[m]),
            angles[m].max(),
        )
d = np.linalg.norm(np.diff(t, axis=0), axis=1)
print(
    "largest steps at (s)",
    ((np.argsort(-d)[:5] + 1) * 0.2).round(1),
    "relative to median",
    np.sort(d)[-5:][::-1] / np.median(d),
)
np.savetxt(
    out / "check.csv",
    np.c_[ids + 1, 100 * dist / span, angles],
    header="sample_1based,delta_percent_span,angle_deg",
    comments="",
    delimiter=",",
    fmt=["%d", "%.5f", "%.5f"],
)
