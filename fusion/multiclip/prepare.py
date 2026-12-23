"""Build a solver input from independently aligned clips on the same metric map."""

import argparse
import json
from pathlib import Path

import numpy as np


def sample_frame(points, confidence, centre, index, rng):
    """Sample smooth surfaces on a half-resolution grid, with camera-facing normals."""
    ray = points - centre.astype("f4")
    distance = np.linalg.norm(ray, axis=2)
    inner = np.s_[2:-2, 2:-2]
    right = points[2:-2, 4:] - points[inner]
    left = points[inner] - points[2:-2, :-4]
    down = points[4:, 2:-2] - points[inner]
    up = points[inner] - points[:-4, 2:-2]
    normal = np.cross(right + left, down + up)
    normal /= np.maximum(np.linalg.norm(normal, axis=-1, keepdims=True), 1e-8)
    incidence = (normal * ray[inner]).sum(-1) / np.maximum(distance[inner], 1e-8)
    normal *= np.where(incidence > 0, -1, 1)[:, :, None]
    spread = np.maximum(np.abs((normal * (right - left)).sum(2)), np.abs((normal * (down - up)).sum(2)))
    # Retain tied values at the percentile. Strict > would drop flat high-confidence patches.
    valid = (confidence[inner] > 2.5) & (confidence[inner] >= np.percentile(confidence, 30))
    valid &= (distance[inner] > 0.7) & (distance[inner] < 11)
    valid &= (points[inner][..., 2] > -0.38) & (points[inner][..., 2] < 3.2)
    valid &= (np.abs(incidence) > 0.2) & (spread < 0.015 * distance[inner])
    y, x = np.where(valid)
    if len(y) > 1300:
        keep = rng.choice(len(y), 1300, replace=False)
        y, x = y[keep], x[keep]
    return np.column_stack(
        [
            points[inner][y, x],
            normal[y, x],
            confidence[inner][y, x],
            distance[inner][y, x],
            x + 2,
            y + 2,
            incidence[y, x],
            np.full(len(y), index),
        ]
    ).astype("f4")


def sample_clip(depth, confidence, poses, intrinsics, offset, rng):
    """Back-project optical Z in metres. Inputs already include the first Sim(3) fit."""
    v, u = np.mgrid[: depth.shape[1] : 2, : depth.shape[2] : 2]
    pixels = np.stack((u, v, np.ones_like(v)), axis=-1)
    for i, pose in enumerate(poses):
        z = depth[i, ::2, ::2]
        xyz = (pixels @ np.linalg.inv(intrinsics[i]).T) * np.where(z > 0, z, np.nan)[..., None]
        world = xyz @ pose[:3, :3].T + pose[:3, 3]
        yield sample_frame(world.astype("f4"), confidence[i, ::2, ::2], pose[:3, 3], offset + i, rng)


def training_returns(xyz):
    """Reserve a grid of 25 cm tiles from fitting, independent of frame holdouts."""
    q = np.floor(xyz[:, :2] * 4).astype("i4")
    withheld = (q[:, 0] * 7 + q[:, 1] * 3) % 11 == 0
    return xyz[(xyz[:, 2] > -0.4) & (xyz[:, 2] < 3.2) & ~withheld, :3]


def interpolate(n, knots):
    """Interpolate clip-local [frame, dx, dy, yaw_deg, scale] seeds."""
    if not knots:
        return np.tile([0.0, 0.0, 0.0, 1.0], (n, 1))
    rows = np.asarray(knots, dtype=float)
    if np.any(np.diff(rows[:, 0]) <= 0) or np.any(rows[:, 4] <= 0):
        raise ValueError("初值帧号必须递增，尺度应为正数")
    return np.column_stack([np.interp(np.arange(1, n + 1), rows[:, 0], col) for col in rows.T[1:]])


def zero_based(numbers, count):
    # An operator entering 0 for the first frame would otherwise index the last one.
    rows = np.asarray(numbers)
    if np.any((rows < 1) | (rows > count) | (rows != np.floor(rows))):
        raise ValueError(f"请使用 1 到 {count} 的整数帧号")
    return rows.astype(int) - 1


def clip_record(entry, site, n, alignment):
    """Equal-length clips can otherwise be silently swapped when applying a solution."""
    record = dict(
        site=entry["site"],
        name=site.get("site"),
        map_id=site["map_id"],
        count=n,
        alignment=entry.get("alignment"),
    )
    if alignment is not None:
        record.update({key: alignment[key] for key in ("first", "last", "anchors")})
        if "floor_z_m" in alignment:
            record["floor_z_m"] = alignment["floor_z_m"]
    return json.dumps(record, sort_keys=True, ensure_ascii=False)


def prepare(path):
    """All frame references in the JSON are one-based, including global match endpoints."""
    path = Path(path)
    cfg = json.loads(path.read_text(encoding="utf-8"))
    rng = np.random.default_rng(230636)
    poses, samples, temporal, anchors, usable, initial = [], [], [], [], [], []
    records = []
    offset = 0
    for entry in cfg["clips"]:
        source = path.parent / entry["site"]
        site = json.loads(source.read_text(encoding="utf-8"))
        if "refined_from" in site:
            raise ValueError("请使用单段初配准的 site.json，避免重复修正深度")
        if not poses:
            map_id = site["map_id"]
            scan = training_returns(np.load(source.parent / site["lidar"], mmap_mode="r"))
        elif site["map_id"] != map_id:
            raise ValueError("各片段必须已配准到同一版本雷达底图")
        alignment = None
        with np.load(source.parent / site["poses"]) as camera:
            p, k, fit = camera["poses_c2w"], camera["intrinsics"], camera["paint_eligible"].astype(bool)
            if "alignment" in entry:
                alignment = json.loads((path.parent / entry["alignment"]).read_text(encoding="utf-8"))
                frames = camera["source_frames"]
                if not np.array_equal(frames, np.arange(alignment["first"], alignment["last"] + 1)):
                    raise ValueError(f"{source} 与 alignment 的源帧范围不符")
                held = [
                    f for a in alignment["anchors"] if a["role"] == "check" for f, _, _ in a["views"]
                ]
                fit[np.isin(frames, held)] = False
        depth = np.load(source.parent / site["depth"], mmap_mode="r")
        confidence = np.load(source.parent / site["confidence"], mmap_mode="r")
        n = len(p)
        records.append(clip_record(entry, site, n, alignment))
        fit[zero_based(entry.get("exclude", []), n)] = False
        for local, x, y, z in entry.get("anchors", []):
            anchors.append([int(zero_based(local, n)) + offset, x, y, z])
        poses.append(p)
        samples.extend(sample_clip(depth, confidence, p, k, offset, rng))
        usable.append(fit)
        initial.append(interpolate(n, entry.get("knots", [])))
        # Never assume that two separately captured clips are adjacent in time.
        temporal.extend((offset + i, offset + i + 1) for i in range(n - 1))
        offset += n

    matches = np.asarray(cfg.get("matches", [])).reshape(-1, 3)
    matches[:, :2] = zero_based(matches[:, :2], offset)
    return dict(
        clip_records=np.asarray(records),
        poses_c2w=np.concatenate(poses),
        scan=scan,
        samples=np.concatenate(samples),
        fit_frames=np.concatenate(usable),
        temporal=np.asarray(temporal, dtype=int).reshape(-1, 2),
        matches=matches.astype(int),
        seams=np.empty(0, dtype=int),
        anchors=np.asarray(anchors, dtype=float).reshape(-1, 4),
        initial=np.concatenate(initial),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    job = prepare(args.config)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("xb") as stream:
        np.savez(stream, **job)
    print(
        f"{len(job['poses_c2w'])} 帧，{job['fit_frames'].sum()} 帧可直接拟合，"
        f"{len(job['samples'])} 个视觉样本，{len(job['scan'])} 个训练回波"
    )


if __name__ == "__main__":
    main()
