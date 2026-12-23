"""Apply a multi-clip correction once and remeasure landmarks and lidar support."""

import argparse
import csv
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial import cKDTree

from alignment.align import Clip, Similarity
from pipeline import relative
from sitefusion.catalog import write_json
from sitefusion.data import Dataset, read_json
from sitefusion.merge import same_map

from .prepare import clip_record


def visual_axes(clip, rotation):
    """Express metric camera centres and rays along the original Map2 axes."""
    poses = clip.P.copy()
    poses[:, :3, :] = rotation.T @ poses[:, :3, :]
    return Clip(clip.first, poses, clip.K, clip.Z, clip.C)


def recheck(clip, anchors, quality, tree, original, regions):
    """Retain the original fit inliers and check points. Never fit another similarity."""
    limits = quality["limits"]
    start, end = quality["source_fit_window"]
    # Coordinate-wise medians commute with translation and positive scale, but not rotation.
    # Match the visual axes used during registration for both sets of observations.
    rotation = np.asarray(quality["rotation"])
    ground = None
    if "floor" in quality:
        # In the rotated coordinates the original map floor has normal R.T @ [0, 0, 1].
        ground = (rotation.T @ [0, 0, quality["floor"]["z_m"]], rotation, 0)
    before = visual_axes(original, rotation)
    after = visual_axes(clip, rotation)
    points, warnings = [], []
    observed = {a["name"]: a for a in anchors}
    if len(observed) != len(quality["anchors"]):
        raise ValueError("配准任务与初配准报告的地标数量不符")
    for old in quality["anchors"]:
        row = observed.get(old["name"])
        if (
            not row
            or row["role"] != old["role"]
            or row.get("method", "floor" if ground else "depth") != old["method"]
            or row["lidar_xyz"] != old["target_m"]
            or not np.allclose(
                rotation @ before.landmark(row, ground), old["predicted_m"], atol=1e-5, rtol=0
            )
        ):
            raise ValueError(f"原始观测与初配准报告不符，请检查地标 {old['name']}")
        try:
            xyz = rotation @ after.landmark(row, ground)
            err = float(np.linalg.norm(xyz - row["lidar_xyz"]))
            points.append(dict(old, predicted_m=xyz.tolist(), error_m=err))
        except ValueError as exc:
            # A correction may collapse the baseline used to triangulate an anchor.
            warnings.append(str(exc))
            points.append(dict(old, predicted_m=None, error_m=None))

    def stats(rows):
        errors = [a["error_m"] for a in rows]
        if None in errors:
            return None, None
        return float(np.sqrt(np.mean(np.square(errors)))), max(errors)

    fit_rmse, fit_max = stats(a for a in points if a["inlier"])
    check_rmse, check_max = stats(a for a in points if a["role"] == "check")
    if fit_max is None or fit_max > limits["fit_tol_m"]:
        warnings.append("原配准内点复测未通过")
    if check_max is None or check_max > limits["check_tol_m"]:
        warnings.append("独立核验点复测未通过")
    passed = not warnings
    identity = Similarity(1.0, np.eye(3), np.zeros(3))
    frames = []
    for i, region in enumerate(regions):
        src = clip.first + i
        samples = clip.samples(i, identity, limits["min_confidence"])
        distances = tree.query(samples, distance_upper_bound=limits["neighbor_m"])[0]
        hits = int(np.isfinite(distances).sum())
        ratio = hits / len(samples) if len(samples) else 0.0
        notes = list(warnings)
        if not start <= src <= end:
            notes.append("超出内点观测时段")
        if len(samples) < limits["min_samples"]:
            notes.append("非水平面样本不足")
        elif ratio < limits["min_ratio"]:
            notes.append("雷达重叠不足或局部失配")
        frames.append(
            {
                "frame": i + 1,
                "source_frame": src,
                "region": region,
                "support_n": len(samples),
                "support_10": hits,
                "ratio": ratio,
                "paint_eligible": not notes,
                "reason": "、".join(notes),
            }
        )
    return {
        "warnings": warnings,
        "anchors": points,
        "checks_passed": passed,
        "fit_rmse_m": fit_rmse,
        "fit_max_m": fit_max,
        "check_rmse_m": check_rmse,
        "check_max_m": check_max,
    }, frames


def export_clip(source, ds, alignment, pose, scale, tree, dest):
    quality = read_json(source.parent / "quality.json")
    first = alignment["first"]
    with np.load(ds.path("poses")) as camera:
        frames = camera["source_frames"]
    if not np.array_equal(frames, np.arange(first, alignment["last"] + 1)):
        raise ValueError(f"{source} 的源帧范围已改变")
    dest.mkdir()
    z = np.lib.format.open_memmap(dest / "depth.npy", mode="w+", dtype="f4", shape=ds.depth.shape)
    np.multiply(ds.depth, scale[:, None, None], out=z)
    z.flush()
    check, rows = recheck(
        Clip(first, pose, ds.k, z, ds.conf),
        alignment["anchors"],
        quality,
        tree,
        Clip(first, ds.c, ds.k, ds.depth, ds.conf),
        ds.regions,
    )
    for row, previous in zip(rows, ds.ok):
        if not previous:
            row["paint_eligible"] = False
            row["reason"] = "初配准未通过" + ("、" + row["reason"] if row["reason"] else "")
    ok = np.array([r["paint_eligible"] for r in rows])
    if not ok.all():
        check["warnings"].append(
            "部分帧未通过核验，详见 frames.csv" if ok.any() else "无可上色帧，详见 frames.csv"
        )
    quality["initial_registration"] = {
        key: quality.pop(key) for key in ("rotation", "translation_m", "surface", "warnings")
    }
    quality.update(
        **check,
        eligible_count=int(ok.sum()),
        status="review" if not ok.any() else "ok" if ok.all() else "partial",
        depth_scale_range=[float(scale.min()), float(scale.max())],
    )
    cfg = dict(ds.cfg)
    for key in ("lidar", "frames", "confidence", "support"):
        if key in cfg:
            cfg[key] = relative(ds.path(key), dest)
    # Old semantic evidence refers to a different surface, even on the same map.
    cfg.pop("initial_objects", None)
    cfg.pop("initial_frame", None)
    cfg.update(
        depth="depth.npy",
        poses="poses.npz",
        camera_csv="frames.csv",
        output="review",
        refined_from=relative(source, dest),
    )
    np.savez(
        dest / "poses.npz",
        poses_c2w=pose,
        intrinsics=ds.k,
        paint_eligible=ok,
        source_frames=frames,
        applied_depth_scale=scale,
    )
    with (dest / "frames.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    write_json(dest / "quality.json", quality)
    write_json(dest / "site.json", cfg)
    return {
        k: quality[k]
        for k in (
            "status",
            "eligible_count",
            "frame_count",
            "fit_rmse_m",
            "fit_max_m",
            "check_rmse_m",
            "check_max_m",
            "warnings",
        )
    }


def apply(config, solution, out):
    config, out = Path(config).resolve(), Path(out).resolve()
    entries = read_json(config)["clips"]
    if out.exists():
        raise ValueError("请为优化结果选择新目录，保留原始标注")
    with np.load(solution, allow_pickle=False) as result:
        if "clip_records" not in result or len(result["clip_records"]) != len(entries):
            raise ValueError("缺少对应的片段记录，请用当前 clips.json 重新 prepare 和 solve")
        records = result["clip_records"]
        poses, scale, rotations, dp = (result[k] for k in ("poses_c2w", "depth_scale", "R", "dp"))
    if not np.all(np.isfinite(scale) & (scale > 0)):
        raise ValueError("逐帧深度乘数必须为有限正数")
    offset, reports, accepted = 0, [], []
    out.parent.mkdir(parents=True, exist_ok=True)
    # The temporary sibling has the same relative path depth as the final directory.
    with TemporaryDirectory(dir=out.parent) as temporary:
        stage = Path(temporary)
        for i, (record, entry) in enumerate(zip(records, entries), 1):
            source = config.parent / entry["site"]
            if "refined_from" in read_json(source):
                raise ValueError("请使用初配准 site.json，避免重复修正深度")
            if "alignment" not in entry:
                raise ValueError(
                    "每段需要原始 alignment.json，请填写 alignment 并重新 prepare 和 solve"
                )
            alignment = read_json(config.parent / entry["alignment"])
            ds = Dataset(source)
            if record != clip_record(entry, ds.cfg, ds.n, alignment):
                raise ValueError(f"第 {i} 段的顺序、配置或观测已改变，请重新 prepare 和 solve")
            if i == 1:
                lidar, tree = ds.xyz, cKDTree(ds.xyz)
            elif not same_map(lidar, ds.xyz):
                raise ValueError("各段雷达坐标或行序不一致，不能共用点索引")
            ix = slice(offset, offset + ds.n)
            p = poses[ix]
            if (
                len(p) != ds.n
                or len(scale[ix]) != ds.n
                or not np.allclose(p[:, :3, :3], rotations[ix] @ ds.rot, atol=1e-8, rtol=0)
                or not np.allclose(p[:, :3, 3], ds.centres + dp[ix], atol=1e-8, rtol=0)
            ):
                raise ValueError(f"第 {i} 段解算结果与初始相机不对应")
            dest = stage / f"clip-{i:03d}"
            summary = export_clip(source, ds, alignment, p, scale[ix], tree, dest)
            path = f"{dest.name}/site.json"
            reports.append(dict(site=path, source=relative(source, stage), **summary))
            if summary["eligible_count"]:
                accepted.append({"site": path})
            offset += ds.n
        if offset != len(poses) or offset != len(scale):
            raise ValueError("解算结果与片段总帧数不符")
        write_json(stage / "report.json", {"clips": reports})
        write_json(stage / "clips.json", {"clips": accepted})
        stage.rename(out)
    return reports


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("solution", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        reports = apply(args.config, args.solution, args.out)
    except (KeyError, ValueError, OSError, np.linalg.LinAlgError) as exc:
        parser.error(str(exc))
    count = sum(r["eligible_count"] > 0 for r in reports)
    print(f"{count}/{len(reports)} 段可上色，详见 {args.out / 'report.json'}")
    if not count:
        raise SystemExit(3)


if __name__ == "__main__":
    main()
