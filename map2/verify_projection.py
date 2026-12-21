"""Reproject COLMAP's two-view inlier matches with the predicted depths and camera poses."""

import csv
import sqlite3
from pathlib import Path

import numpy as np

db = sqlite3.connect("file:office.db?immutable=1", uri=True)
out = Path("Map2/cpu_result")
frames = {
    int(name.split(".")[0]) - 1: i
    for i, name in db.execute("SELECT image_id,name FROM images")
}
kp = {
    i: (np.frombuffer(a, np.float32).reshape(-1, m)[:, :2] * 512 / 1920 - 0.5)
    for i, m, a in db.execute("SELECT image_id,cols,data FROM keypoints")
}
pred = []
for f in sorted(out.glob("*.npz")):
    with np.load(f) as z:
        pred.extend(zip(z["poses_c2w"], z["intrinsics"], z["depth"][:, :, :, 0]))


def error(i, j):
    a, b = frames[i], frames[j]
    rec = db.execute(
        "select data from two_view_geometries where pair_id=?",
        (min(a, b) * 2147483647 + max(a, b),),
    ).fetchone()
    if not rec or not rec[0]:
        return []
    idx = np.frombuffer(rec[0], np.uint32).reshape(-1, 2)
    if a > b:
        idx = idx[:, ::-1]
    x = kp[a][idx[:, 0]]
    y = kp[b][idx[:, 1]]
    T, K, D = pred[i]
    T2, K2, _ = pred[j]
    pix = np.clip(np.rint(x).astype(int), [0, 0], [511, 287])
    z = D[pix[:, 1], pix[:, 0]]
    xyz = (np.column_stack((x, np.ones(len(x)))) @ np.linalg.inv(K).T) * z[:, None]
    world = xyz @ T[:3, :3].T + T[:3, 3]
    proj = (world - T2[:3, 3]) @ T2[:3, :3] @ K2.T
    return np.linalg.norm(proj[:, :2] / proj[:, 2:] - y, axis=1)


with (out / "reprojection.csv").open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["frame_1based", "to_frame", "matches", "median_px", "p90_px"])
    for step in [1, 4, 8]:
        rows = []
        for i in range(len(pred) - step):
            e = error(i, i + step)
            if len(e):
                med, p90 = np.percentile(e, [50, 90])
                rows.append((i, len(e), med, p90))
                w.writerow([i + 1, i + 1 + step, len(e), med, p90])
        print(
            "step",
            step,
            "pairs",
            len(rows),
            "/",
            len(pred) - step,
            "matches",
            sum(r[1] for r in rows),
        )
        for name, rr in [
            ("first", [r for r in rows if r[0] + step <= 52]),
            ("last", [r for r in rows if r[0] >= 52]),
            ("all", rows),
        ]:
            if rr:
                print(
                    name,
                    len(rr),
                    "median of pair medians px",
                    np.median([r[2] for r in rr]),
                    "max",
                    max(r[2] for r in rr),
                )
