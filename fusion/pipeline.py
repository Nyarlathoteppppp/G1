# /// script
# requires-python = ">=3.12"
# dependencies = ["numpy","scipy","pillow"]
# ///
"""Prepare one continuous phone clip, import or run Map2, fit it and start a new site."""

import argparse
import csv
import json
import os
import subprocess
from pathlib import Path

from alignment.align import run as register
from sitefusion.catalog import write_json
from sitefusion.data import read_json

ROOT = Path(__file__).resolve().parent


def relative(p, base):
    return os.path.relpath(Path(p).resolve(), Path(base).resolve())


def prepare(video, lidar, dest, site, map_id, region, step, support=None):
    video, lidar, dest = Path(video).resolve(), Path(lidar).resolve(), Path(dest).resolve()
    if not lidar.is_file():
        raise ValueError("未找到米制雷达图")
    if step < 1:
        raise ValueError("抽帧间隔不能小于 1")
    probe = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=width,height:stream_side_data=rotation:frame=best_effort_timestamp_time",
                "-of",
                "json",
                str(video),
            ]
        )
    )
    stream = probe["streams"][0]
    w, h = stream["width"], stream["height"]
    if any(abs(k.get("rotation", 0)) % 180 == 90 for k in stream.get("side_data_list", [])):
        w, h = h, w
    if abs(w / h - 512 / 288) > 0.01:
        raise ValueError("本地 512×288 推理使用横屏 16:9，当前素材宽高比不一致，不能直接拉伸对齐")
    pts = [float(r["best_effort_timestamp_time"]) for r in probe["frames"]]
    # Reject a reused directory: leftover JPGs change the frame order read by Map2.
    dest.mkdir(parents=True, exist_ok=False)
    frames = dest / "frames"
    frames.mkdir()
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-i",
            str(video),
            "-map",
            "0:v:0",
            "-vf",
            rf"select=not(mod(n\,{step}))",
            "-fps_mode",
            "vfr",
            "-q:v",
            "2",
            str(frames / "%04d.jpg"),
        ],
        check=True,
    )
    sampled = range(0, len(pts), step)
    if len(list(frames.glob("*.jpg"))) != len(sampled):
        raise ValueError("视频实际抽帧数和时间戳不一致，不能按序号配对")
    with (dest / "frames.csv").open("w", newline="", encoding="utf-8") as fp:
        writer = csv.writer(fp)
        writer.writerow(["file", "source_frame_0based", "pts_s"])
        for j, k in enumerate(sampled, 1):
            writer.writerow([f"{j:04d}.jpg", k, f"{pts[k] - pts[0]:.6f}"])
    job = dict(site=site, title=region, map_id=map_id, video=relative(video, dest), step=step)
    if support is not None:
        job["support"] = relative(support, dest)
    write_json(dest / "job.json", job)
    write_json(
        dest / "alignment.json",
        dict(
            lidar=relative(lidar, dest),
            map2="map2",
            frames="frames",
            region=region,
            first=1,
            last=len(sampled),
            surface=False,
            anchors=[],
        ),
    )
    print(f"已抽取 {len(sampled)} 帧。用选点页读入 {dest / 'alignment.json'}，完成后在相同目录保存。")


def infer(job, port, weights, interval):
    job = Path(job).resolve()
    weights = Path(weights).resolve()
    source = Path(port).resolve() / "cpu_infer.py"
    subprocess.run(
        [
            "uv",
            "run",
            "--offline",
            "--python",
            "3.12",
            str(source),
            "--checkpoint",
            str(weights / "model_weights.pt"),
            "--config",
            str(weights / "config.json"),
            "--images",
            str(job / "frames"),
            "--output",
            str(job / "map2"),
            "--width",
            "512",
            "--height",
            "288",
            "--keyframe-interval",
            str(interval),
        ],
        check=True,
    )


def fit_job(job, output):
    job = Path(job).resolve()
    output = Path(output).resolve()
    metadata = read_json(job / "job.json")
    cfg = read_json(job / "alignment.json")
    # The same filename with a new transform would silently change all saved surface marks.
    if output.exists():
        raise ValueError("请为此次配准选择新输出目录，旧版标注保留在旧目录")
    quality = register(job / "alignment.json", output)
    review = dict(
        site=metadata["site"],
        title=metadata["title"],
        map_id=metadata["map_id"],
        lidar=relative(job / cfg["lidar"], output),
        poses="poses.npz",
        camera_csv="frames.csv",
        frames="frames",
        depth="depth.npy",
        confidence="confidence.npy",
        output="review",
        support_radius_m=0.20,
        surface_tolerance_m=0.06,
        jump_m=0.12,
        min_confidence=quality["limits"]["min_confidence"],
        review_views=8,
    )
    if "support" in metadata:
        review["support"] = relative(job / metadata["support"], output)
    write_json(output / "site.json", review)
    print(
        f"可标注帧 {quality['eligible_count']} / {quality['frame_count']}，"
        f"独立核验地标三维 RMSE {quality['check_rmse_m'] * 100:.2f} 厘米"
    )
    for warning in quality["warnings"]:
        print(warning)
    print(output / "site.json")
    return quality


def main():
    p = argparse.ArgumentParser(description="连续短片采集和配准，不连接 G1")
    modes = p.add_subparsers(dest="command", required=True)
    start = modes.add_parser("prepare")
    start.add_argument("video", type=Path)
    start.add_argument("lidar", type=Path)
    start.add_argument("dest", type=Path, help="新建目录")
    start.add_argument("--site", required=True)
    start.add_argument("--map-id", required=True)
    start.add_argument("--region", required=True)
    start.add_argument("--step", type=int, default=6)
    start.add_argument("--support", type=Path)
    ai = modes.add_parser("infer")
    ai.add_argument("job", type=Path)
    ai.add_argument("--port", type=Path, default=ROOT.parent / "map2/port", help="CPU 移植代码目录")
    ai.add_argument("--weights", type=Path, default=ROOT.parent / "map2/Map2/weights")
    ai.add_argument("--interval", type=int, default=5)
    fit = modes.add_parser("align")
    fit.add_argument("job", type=Path)
    fit.add_argument("output", type=Path)
    kwargs = vars(p.parse_args())
    name = kwargs.pop("command")
    try:
        if name == "prepare":
            prepare(**kwargs)
        elif name == "infer":
            infer(**kwargs)
        else:
            if not fit_job(**kwargs)["eligible_count"]:
                raise SystemExit(3)
    except (ValueError, OSError, KeyError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
