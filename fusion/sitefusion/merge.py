"""Combine verified per-clip colour layers by row on one measured LiDAR map."""

import os
from pathlib import Path

import numpy as np
from plyfile import PlyData, PlyElement

from .catalog import write_json
from .data import Dataset, read_json
from .paint import paint


def same_map(reference, other):
    # Two exports can have identical names and point counts but different row order.
    # Matching by row in that case puts valid colours on unrelated surfaces.
    if reference.shape != other.shape:
        return False
    if Path(reference.filename).samefile(other.filename):
        return True
    return np.array_equal(reference, other)


def vertices(lidar):
    dtype = lidar.dtype.newbyteorder("<")
    fields = [(k, dtype) for k in "xyz"]
    if lidar.shape[1] == 4:
        fields.append(("intensity", dtype))
    fields += [(k, "u1") for k in ("red", "green", "blue", "has_rgb")]
    fields += [(k, "<i4") for k in ("clip_id", "image_id", "u", "v", "witness_frame")]
    cloud = np.zeros(len(lidar), dtype=fields)
    for i, k in enumerate(("x", "y", "z", "intensity")[: lidar.shape[1]]):
        cloud[k] = lidar[:, i]
    # Grey is a display convention only. has_rgb distinguishes it from real grey pixels.
    for k in ("red", "green", "blue"):
        cloud[k] = 144
    return cloud


def add_layer(cloud, best_gap, source, clip_id):
    """Minimum optical depth error wins. A tie keeps the first clip in the manifest."""
    rows, gaps = source["lidar_row"], source["gap_m"]
    take = gaps < best_gap[rows]
    chosen = rows[take]
    best_gap[chosen] = gaps[take]
    cloud["clip_id"][chosen] = clip_id
    cloud["has_rgb"][chosen] = 1
    for name in ("image_id", "witness_frame"):
        cloud[name][chosen] = source[name][take]
    for names, field in [(("red", "green", "blue"), "rgb"), (("u", "v"), "uv")]:
        for name, values in zip(names, source[field][take].T):
            cloud[name][chosen] = values


def merge_sites(manifest, out):
    """Paint fresh layers, then export all measured vertices in original row order."""
    manifest, out = Path(manifest).resolve(), Path(out).resolve()
    entries = read_json(manifest)["clips"]
    if not entries:
        raise ValueError("没有可合并的片段，请先查看分段核验报告")
    configs = [manifest.parent / entry["site"] for entry in entries]
    datasets = [Dataset(path) for path in configs]
    first = datasets[0]
    if any(ds.cfg["map_id"] != first.cfg["map_id"] for ds in datasets):
        raise ValueError("片段的 map_id 不同，请按各自底图分别融合")
    if any(not same_map(first.xyz, ds.xyz) for ds in datasets[1:]):
        raise ValueError("雷达坐标或行序不同，不能按行号合并。请基于同一份底图重新配准")
    if len({ds.cfg["site"] for ds in datasets}) != len(datasets):
        raise ValueError("片段 site 重复，不能区分照片和标注来源")
    out.mkdir(parents=True, exist_ok=False)
    lidar = np.load(first.path("lidar"), mmap_mode="r")
    cloud = vertices(lidar)
    best_gap = np.full(len(lidar), np.inf)
    reports = []
    for i, ds in enumerate(datasets, 1):
        layer = out / f"clip-{i:03d}"
        # The manifest may omit a rejected clip, so its index need not be the job number.
        info = dict(
            clip_id=i,
            site=ds.cfg["site"],
            config=os.path.relpath(configs[i - 1], out),
            frames=ds.n,
            eligible_frames=int(ds.ok.sum()),
        )
        reports.append(info)
        if ds.ok.any():
            ds.tree = first.tree  # The map and row order have been checked above.
            stats = paint(ds, layer)
            with np.load(layer / "photo_source.npz") as source:
                add_layer(cloud, best_gap, source, i)
            info.update(colored_before_merge=stats["colored_points"], layer=layer.name)
        else:
            info.update(colored_before_merge=0, layer=None)
    totals = np.bincount(cloud["clip_id"], minlength=len(entries) + 1)
    for info in reports:
        info["retained_points"] = int(totals[info["clip_id"]])
    count = int(totals[1:].sum())
    report = dict(
        map_id=first.cfg["map_id"],
        manifest=os.path.relpath(manifest, out),
        lidar_points=len(lidar),
        colored_points=count,
        fraction=count / len(lidar),
        clips=reports,
    )
    write_json(out / "fusion.json", report)
    if count:
        PlyData(
            [PlyElement.describe(cloud, "vertex")],
            byte_order="<",
            comments=[
                "LiDAR metres, Z up. Original row order. has_rgb=0 means grey placeholder.",
                "clip_id is 1-based in fusion.json. image_id is a 1-based frame within that site.",
            ],
        ).write(str(out / "fused.ply"))
    return report
