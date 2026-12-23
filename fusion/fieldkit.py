"""Attach existing Map2 predictions to a map, align clips, and build a full colour layer."""

import argparse
from pathlib import Path

import numpy as np
from plyfile import PlyData

from alignment.align import prediction_files
from pipeline import fit_job, relative
from sitefusion.catalog import write_json
from sitefusion.data import read_json
from sitefusion.merge import merge_sites


def metric_map(source):
    """Keep row indices stable for the picker, support array and colour provenance."""
    if source.suffix.lower() == ".ply":
        vertex = PlyData.read(str(source))["vertex"]
        fields = ["x", "y", "z"]
        if "intensity" in vertex.data.dtype.names:
            fields.append("intensity")
        points = np.column_stack([vertex[name] for name in fields])
    else:
        points = np.load(source, mmap_mode="r")
    if points.ndim != 2 or points.shape[1] not in (3, 4) or points.dtype not in ("<f4", "<f8"):
        raise ValueError("雷达图需为米制 XYZ 或 XYZI，使用 float32 / float64")
    return points


def frame_range(folder, images, entry):
    """Find the source interval by raw_indices, not by the number of prediction batches."""
    indices = []
    for path in prediction_files(folder):
        with np.load(path) as batch:
            indices.extend(int(i) + 1 for i in batch["raw_indices"])
    if not indices:
        raise ValueError(f"{folder} 没有 Map2 分批预测，只有 PLY 时请使用 cloud_pair.py")
    first, last = entry.get("first", min(indices)), entry.get("last", max(indices))
    selected = sorted(i for i in indices if first <= i <= last)
    if not selected or selected != list(range(first, last + 1)) or first < 1:
        raise ValueError(f"{folder} 的源帧不连续或重复，请按分段指定 first、last")
    for i in selected:
        name = images / f"{i:04d}.jpg"
        if not name.is_file():
            raise ValueError(f"缺少与 Map2 输入一一对应的源图 {name}")
    return first, last


def init(config, out):
    """Generate independent picker jobs. Already-built models stay in place."""
    config, out = Path(config).resolve(), Path(out).resolve()
    spec = read_json(config)
    entries = spec["clips"]
    names = [entry["site"] for entry in entries]
    if not names or len(set(names)) != len(names):
        raise ValueError("至少需要一段视频，每段使用不同的 site 名称")
    plans = []
    for entry in entries:
        folder, images = (config.parent / entry[key] for key in ("map2", "frames"))
        first, last = frame_range(folder, images, entry)
        plans.append((entry, folder, images, first, last))

    lidar = config.parent / spec["lidar"]
    points = metric_map(lidar)
    map_id = spec["map_id"]
    if "support" in spec:
        # Geometry review looks up the observation count by LiDAR row number.
        support = np.load(config.parent / spec["support"], mmap_mode="r")
        if support.ndim != 2 or len(support) != len(points) or support.shape[1] < 2:
            raise ValueError("support.npy 应与雷达图逐行对应，第二列为不同扫描帧数")
    out.mkdir(parents=True, exist_ok=False)
    if lidar.suffix.lower() == ".ply":
        lidar = out / "lidar.npy"
        np.save(lidar, points)
    jobs = []
    for index, (entry, folder, images, first, last) in enumerate(plans, 1):
        job = out / f"clip-{index:03d}"
        region = entry.get("region", entry["site"])
        meta = dict(site=entry["site"], title=region, map_id=map_id)
        if "support" in spec:
            meta["support"] = relative(config.parent / spec["support"], job)
        write_json(job / "job.json", meta)
        alignment = dict(
            lidar=relative(lidar, job),
            map2=relative(folder, job),
            frames=relative(images, job),
            region=region,
            first=first,
            last=last,
            surface=False,
            anchors=entry.get("anchors", []),
        )
        if "floor_z_m" in entry:
            alignment["floor_z_m"] = entry["floor_z_m"]
        write_json(job / "alignment.json", alignment)
        jobs.append(job.name)
        print(f"{entry['site']} 源帧 {first}–{last}  {job / 'alignment.json'}")
    write_json(out / "jobs.json", dict(map_id=map_id, jobs=jobs))
    print(f"选点用雷达图 {lidar.resolve()}")
    return jobs


def fuse(source, out):
    """Run alignment and painting. Preserve failed quality reports alongside usable clips."""
    source, out = Path(source).resolve(), Path(out).resolve()
    if (source / "job.json").is_file():
        jobs = [source]  # Single raw-video job from pipeline.py prepare / infer.
    else:
        jobs = [source / name for name in read_json(source / "jobs.json")["jobs"]]
    for job in jobs:
        if not read_json(job / "alignment.json")["anchors"]:
            raise ValueError(f"请先在 alignment/picker.html 完成 {job / 'alignment.json'} 的对应点")
    out.mkdir(parents=True, exist_ok=False)
    included, reports = [], []
    for i, job in enumerate(jobs, 1):
        fit = out / f"clip-{i:03d}"
        name = read_json(job / "job.json")["site"]
        try:
            quality = fit_job(job, fit)
        except ValueError as exc:
            # A bad correspondence in one clip must not discard other independent fits.
            reports.append(dict(site=name, eligible_frames=0, error=str(exc)))
            print(f"{name} 未配准，已排除。{exc}")
            continue
        reports.append(
            dict(
                site=name,
                quality=relative(fit / "quality.json", out),
                eligible_frames=quality["eligible_count"],
                total_frames=quality["frame_count"],
                check_rmse_m=quality["check_rmse_m"],
                warnings=quality["warnings"],
            )
        )
        if quality["eligible_count"]:
            included.append(
                dict(
                    site=relative(fit / "site.json", out),
                    alignment=relative(job / "alignment.json", out),
                )
            )
    write_json(out / "report.json", dict(clips=reports))
    write_json(out / "clips.json", dict(clips=included))
    if not included:
        print(f"无合格片段。请查看 {out / 'report.json'}")
        return None
    return merge_sites(out / "clips.json", out / "merged")


def main():
    p = argparse.ArgumentParser(
        prog="bash run.sh site", description="已有雷达图和视频重建结果的离线融合"
    )
    modes = p.add_subparsers(dest="command", required=True)
    for command, help_text in (
        ("init", "用场地配置生成选点任务，不重跑视觉模型"),
        ("fuse", "从已选点的任务目录配准、核验、着色并汇总全图"),
        ("merge", "读取 clips.json，按同一雷达图合并已配准片段"),
    ):
        parser = modes.add_parser(command, help=help_text)
        parser.add_argument("source", type=Path)
        parser.add_argument("--out", required=True, type=Path, help="新输出目录")
    args = p.parse_args()
    try:
        if args.command == "init":
            init(args.source, args.out)
            return
        if args.command == "fuse":
            report = fuse(args.source, args.out)
            dest = args.out / "merged"
        else:
            report = merge_sites(args.source, args.out)
            dest = args.out
        if not report or not report["colored_points"]:
            if report:
                print(f"无多视角一致的颜色。请查看 {dest / 'fusion.json'}")
            raise SystemExit(3)
        print(
            f"着色 {report['colored_points']:,} / {report['lidar_points']:,} 点，{dest / 'fused.ply'}"
        )
    except (KeyError, ValueError, OSError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
