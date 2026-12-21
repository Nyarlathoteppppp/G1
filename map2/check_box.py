import csv
from pathlib import Path

import numpy as np

root = Path.cwd() / "Map2"
data = []
for f in sorted((root / "cpu_result").glob("*.npz")):
    with np.load(f) as z:
        data.extend(
            zip(
                z["poses_c2w"],
                z["intrinsics"],
                z["depth"][:, :, :, 0],
                z["raw_indices"],
            )
        )
assert [v[3] for v in data] == list(range(68))
marks = [(1, 270, 191), (25, 272, 183), (31, 257, 208), (37, 310, 257)]
pts = []
rows = []
for i, x, y in marks:
    T, K, D, _ = data[i - 1]
    p = (
        T[:3, :3]
        @ np.linalg.solve(K, [x, y, 1])
        * np.median(D[y - 2 : y + 3, x - 2 : x + 3])
        + T[:3, 3]
    )
    pts.append(p)
for i, x, y in marks:
    T, K, D, _ = data[i - 1]
    a = (np.array(pts) - T[:3, 3]) @ T[:3, :3] @ K.T
    uv = a[:, :2] / a[:, 2:]
    e = np.linalg.norm(uv - [x, y], axis=1)
    print(i, np.round(uv, 1), e.round(2))
    rows.append([i, x, y, *pts[len(rows)], *e])
with (root / "box_check.csv").open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        [
            "frame",
            "u",
            "v",
            "x_rel",
            "y_rel",
            "z_rel",
            *[f"err_from_{m[0]}_px" for m in marks],
        ]
    )
    w.writerows(rows)
print(np.median(np.array(rows)[:, 6:][~np.eye(4, dtype=bool)]))
