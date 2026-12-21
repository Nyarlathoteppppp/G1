"""Visualize relative-scale Map 2.0 outputs for this 16:9 phone run, compare camera tracks."""

import csv
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

root = Path(__file__).resolve().parent

out = (
    Path(sys.argv[1]).resolve()
    if len(sys.argv) > 1
    else Path.cwd() / "Map2" / "cpu_result"
)
source = out.parent.parent
meta = json.loads((out / "manifest.json").read_text())
w, h = meta["input_wh"]
rows = list(csv.DictReader((source / "frames.csv").open()))
data = []
cams = {}
trace = []
for item in meta["completed_outputs"]:
    z = np.load(out / item)
    for j, i in enumerate(z["raw_indices"]):
        dep = z["depth"][j, :, :, 0]
        K = z["intrinsics"][j]
        T = z["poses_c2w"][j]
        cf = z["depth_conf"][j]
        fn = rows[i]["file"]
        cams[fn] = (T[:3, 3], T[:3, :3].T)
        trace.append(
            [fn, rows[i]["pts_s"], *T[:3, 3], K[0, 0], K[1, 1], float(np.median(cf))]
        )
        rgb = np.asarray(
            Image.open(source / "frames" / fn)
            .convert("RGB")
            .resize((w, h), Image.Resampling.BOX)
        )
        y, x = np.mgrid[:h:2, :w:2]
        d = dep[y, x]
        q = cf[y, x]
        ok = (d > 0) & np.isfinite(d) & np.isfinite(q)
        pix = np.stack([x, y, np.ones_like(x)], -1)
        xyz = (pix @ np.linalg.inv(K).T * d[..., None]) @ T[:3, :3].T + T[:3, 3]
        data.append(np.column_stack((xyz[ok], rgb[y, x][ok], q[ok])))
with (out / "trajectory.csv").open("w") as f:
    wr = csv.writer(f, lineterminator="\n")
    wr.writerow(
        [
            "file",
            "time_s",
            "x_relative",
            "y_relative",
            "z_relative",
            "fx",
            "fy",
            "median_confidence",
        ]
    )
    wr.writerows(trace)
a = np.concatenate(data)
print(
    "points",
    len(a),
    "confidence",
    np.percentile(a[:, -1], [0, 25, 50, 75, 100]),
    "depth spread",
    np.percentile(a[:, 2], [0, 1, 50, 99, 100]),
)
v = np.empty(
    len(a), dtype=[("xyz", "<f4", (3,)), ("rgb", "u1", (3,)), ("confidence", "<f4")]
)
v["xyz"] = a[:, :3]
v["rgb"] = a[:, 3:6]
v["confidence"] = a[:, 6]
with (out / "scene.ply").open("wb") as f:
    f.write(
        f"""ply
format binary_little_endian 1.0
comment relative scale, horizontal and vertical stride 2
element vertex {len(a)}
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
property float confidence
end_header
""".encode()
    )
    v.tofile(f)
subset = a[a[:, 6] >= np.median(a[:, 6])]
pts = subset[
    np.random.default_rng(1).choice(
        len(subset), min(145000, len(subset)), replace=False
    )
]
n = len(cams)


def norm(p):
    return p / np.linalg.norm(p)


up = norm(np.mean([-R[1] for pos, R in cams.values()], 0))
right = norm(np.cross(np.mean([R[2] for pos, R in cams.values()], 0), up))
M = np.stack([right, np.cross(up, right), up], axis=1)
assert np.allclose(M.T @ M, np.eye(3))
xyz = pts[:, :3] @ M
centers = np.stack([v[0] @ M for v in cams.values()])
low, high = np.percentile(xyz, [1, 99], axis=0)
mid = (np.minimum(low, centers.min(0)) + np.maximum(high, centers.max(0))) * 0.5
span = np.maximum(high, centers.max(0)) - np.minimum(low, centers.min(0))
frames = []
for f in csv.DictReader((source / "frames.csv").open()):
    c = cams.get(f["file"])
    frames.append(
        [
            float(f["pts_s"]),
            int(f["source_frame_0based"]),
            None
            if c is None
            else np.stack([c[0] @ M - mid, c[1][2] @ M, c[1][0] @ M, -c[1][1] @ M])
            .round(6)
            .tolist(),
        ]
    )
print(len(frames), n, len(xyz), span)
model = {
    "p": np.column_stack([xyz - mid, pts[:, 3:6]]).round(5).tolist(),
    "size": span.tolist(),
    "c": frames,
    "n": n,
    "e": str(w) + " × " + str(h),
}
page = (
    (root / "phone_view.template")
    .read_text()
    .replace("1.42:1", "1.20:1")
    .replace("COLMAP", "LingBot-Map 2.0 · CPU")
    .replace("注册帧", "预测帧")
    .replace("已注册", "已预测")
    .replace("像素重投影误差", "推理分辨率")
    .replace("RGB 稀疏点云", "较高置信度 RGB 抽样")
    .replace("棕色区间未定位，不插值", "非实测轨迹，未标定尺度")
    .replace("办公室 · 手机相机轨迹", "办公室 · 视觉重建")
)
(out.parent / "横屏Map2.html").write_text(
    page.replace(
        "MODEL_JSON", json.dumps(model, separators=(",", ":"), allow_nan=False)
    )
)
