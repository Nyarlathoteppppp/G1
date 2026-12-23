"""Reconstruct relative XYZ and RGB from a Map2 sequence. Rendering is optional."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from PIL import Image

root = Path(__file__).resolve().parent


def reconstruct(out, source):
    """Backproject the predictions using their source RGB frames and camera poses."""
    meta = json.loads((out / "manifest.json").read_text())
    w, h = meta["input_wh"]
    with (source / "frames.csv").open() as f:
        rows = list(csv.DictReader(f))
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
            trace.append([fn, rows[i]["pts_s"], *T[:3, 3], K[0, 0], K[1, 1], float(np.median(cf))])
            rgb = np.asarray(
                Image.open(source / "frames" / fn).convert("RGB").resize((w, h), Image.Resampling.BOX)
            )
            y, x = np.mgrid[:h:2, :w:2]
            d = dep[y, x]
            q = cf[y, x]
            ok = (d > 0) & np.isfinite(d) & np.isfinite(q)
            pix = np.stack([x, y, np.ones_like(x)], -1)
            xyz = (pix @ np.linalg.inv(K).T * d[..., None]) @ T[:3, :3].T + T[:3, 3]
            data.append(np.column_stack((xyz[ok], rgb[y, x][ok], q[ok])))
    return np.concatenate(data), trace, cams, rows, w, h


def write_geometry(out, a, trace):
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
    print(
        "points",
        len(a),
        "confidence",
        np.percentile(a[:, -1], [0, 25, 50, 75, 100]),
        "depth spread",
        np.percentile(a[:, 2], [0, 1, 50, 99, 100]),
    )
    v = np.empty(len(a), dtype=[("xyz", "<f4", (3,)), ("rgb", "u1", (3,)), ("confidence", "<f4")])
    v["xyz"] = a[:, :3]
    v["rgb"] = a[:, 3:6]
    v["confidence"] = a[:, 6]
    with (out / "scene.ply").open("wb") as f:
        f.write(
            (
                "ply\nformat binary_little_endian 1.0\n"
                "comment relative scale, horizontal and vertical stride 2\n"
                f"element vertex {len(a)}\n"
                "property float x\nproperty float y\nproperty float z\n"
                "property uchar red\nproperty uchar green\nproperty uchar blue\n"
                "property float confidence\nend_header\n"
            ).encode("ascii")
        )
        v.tofile(f)


def sample_cloud(a, cams, rows):
    """Use a fixed sample order so hand-picked point indices remain meaningful."""
    subset = a[a[:, 6] >= np.median(a[:, 6])]
    pts = subset[np.random.default_rng(1).choice(len(subset), min(145000, len(subset)), replace=False)]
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
    for f in rows:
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
    return (xyz - mid).round(5), pts[:, 3:6].astype(np.uint8), frames, span


def write_viewer(out, xyz, rgb, frames, span, n, w, h):
    model = {
        "p": np.column_stack([xyz, rgb]).tolist(),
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
        page.replace("MODEL_JSON", json.dumps(model, separators=(",", ":"), allow_nan=False))
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", nargs="?", type=Path, default=Path("Map2/cpu_result"))
    parser.add_argument("--source", type=Path, help="Directory containing frames.csv and frames/")
    parser.add_argument(
        "--geometry-only", action="store_true", help="Write just scene.ply and trajectory.csv"
    )
    args = parser.parse_args()
    out = args.out.resolve()
    a, trace, cams, rows, w, h = reconstruct(out, args.source or out.parent.parent)
    write_geometry(out, a, trace)
    if not args.geometry_only:
        write_viewer(out, *sample_cloud(a, cams, rows), len(cams), w, h)


if __name__ == "__main__":
    main()
