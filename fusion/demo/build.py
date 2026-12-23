"""Render the existing public samples or a private pipeline output as one offline HTML."""

import argparse
import base64
import json
import zlib
from pathlib import Path

import numpy as np
from PIL import Image

from sitefusion.data import Dataset, read_json

from . import public_points

HERE = Path(__file__).resolve().parent


def site_points(site, lidar_step, pixel_step):
    """Use metric depth and the aligned optical frame, never the unscaled network output."""
    ds = Dataset(site)
    quality = read_json(site.parent / "quality.json")
    if not ds.ok.any():
        raise ValueError("没有通过配准核验的画面，请查看 quality.json 和 frames.csv")
    v, u = np.mgrid[: ds.h : pixel_step, : ds.w : pixel_step].reshape(2, -1)
    px = np.column_stack((u, v, np.ones_like(v)))
    points, colors = [], []
    for i in np.flatnonzero(ds.ok):
        depth = ds.depth[i, v, u]
        use = np.isfinite(depth) & (depth > 0)
        if ds.conf is not None:
            use &= ds.conf[i, v, u] >= ds.qmin
        rays = px[use] @ ds.inv_k[i].T
        p = rays * depth[use, None]
        points.append((p @ ds.rot[i].T + ds.centres[i]).astype(np.float32))
        with Image.open(ds.frame_path(int(i) + 1)) as im:
            colors.append(np.asarray(im.convert("RGB"))[v[use], u[use]])
    anchors = [
        dict(
            name=a["name"],
            role=a["role"],
            lidar=a["target_m"],
            visual=a["predicted_m"],
            error_cm=100 * a["error_m"],
            inlier=a["inlier"],
        )
        for a in quality["anchors"]
    ]
    stats = {k: quality[k] for k in ("fit_count", "check_count", "scale_m_per_unit", "inliers")}
    for key in ("fit_rmse", "check_rmse", "check_max"):
        stats[key + "_cm"] = 100 * quality[key + "_m"]
    return dict(
        lidar=ds.xyz[::lidar_step],
        visual=np.concatenate(points),
        rgb=np.concatenate(colors),
        trajectory=ds.centres,
        forward=ds.rot[:, :, 2],
        frames_ok=ds.ok.tolist(),
        stats=stats,
        anchors=anchors,
        title=ds.cfg["title"],
        private=True,
    )


def compressed(values):
    return base64.b64encode(zlib.compress(values.tobytes(), level=6)).decode("ascii")


def encode(scene):
    """Round display buffers to mm. Keep metrics and trajectories at source precision."""
    data = dict(scene)
    xyz = np.concatenate((data.pop("lidar"), data.pop("visual")))
    rgb = data.pop("rgb")
    if not len(rgb):
        raise ValueError("没有满足置信度条件的视觉点，请检查相机预测及配准")
    data["lidarCount"] = len(xyz) - len(rgb)
    data["visualCount"] = len(rgb)
    data["xyz"] = compressed(np.rint(xyz * 1000).astype("<i4"))
    data["rgb"] = compressed(np.ascontiguousarray(rgb, dtype=np.uint8))
    data["trajectory"] = scene["trajectory"].tolist()
    data["forward"] = scene["forward"].tolist()
    data.setdefault("frames_ok", [True] * len(scene["trajectory"]))
    data.setdefault("title", "办公室 · 玻璃隔断")
    data.setdefault("private", False)
    return json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace(
        "<", r"\u003c"
    )


def export(scene, output):
    page = (HERE / "viewer.template").read_text(encoding="utf-8")
    page = page.replace("/*CSS*/", (HERE / "viewer.css").read_text(encoding="utf-8"))
    page = page.replace("/*JS*/", (HERE / "viewer.js").read_text(encoding="utf-8"))
    page = page.replace("%%PAYLOAD%%", encode(scene))
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(page, encoding="utf-8")
    stats = scene["stats"]
    print(
        f"雷达 {len(scene['lidar']):,} 点，视觉 {len(scene['visual']):,} 点，轨迹 {len(scene['trajectory'])} 帧"
    )
    print(f"核验点三维 RMSE {stats['check_rmse_cm']:.2f} cm，最大偏差 {stats['check_max_cm']:.2f} cm")
    print(output.resolve())


def main():
    p = argparse.ArgumentParser(description="离线叠图，默认仅解码仓库中已公开的两个样例")
    p.add_argument("--site", type=Path, help="pipeline.py align 生成的 site.json")
    p.add_argument("--lidar-step", type=int, default=6, help="自有雷达图的显示抽样步长")
    p.add_argument("--pixel-step", type=int, default=6, help="自有视频的显示像素步长")
    p.add_argument("--out", type=Path, help="输出的独立 HTML 路径")
    args = p.parse_args()
    if args.site:
        if min(args.lidar_step, args.pixel_step) < 1:
            p.error("抽样步长至少为 1")
        out = args.out or args.site.parent / "review/fusion.html"
        if out.resolve() == (HERE / "office.html").resolve():
            p.error("这个路径是受版本控制的公开样例，请把场地数据保存在私有工作目录")
        data = site_points(args.site, args.lidar_step, args.pixel_step)
        print("此文件包含自有场地结构、标记和轨迹。请只在内部使用。")
    else:
        data = public_points.load()
        out = args.out or Path("field/office.html")
    export(data, out)


if __name__ == "__main__":
    main()
