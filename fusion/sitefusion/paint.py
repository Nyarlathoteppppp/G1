"""Reusable per-clip RGB assignment. Leave every measured coordinate untouched."""

from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import maximum_filter, minimum_filter

from .catalog import write_json


def visible(ds, frame):
    """Project only points in a sphere around the camera; exclude discontinuities and occlusions."""
    i = frame - 1
    origin = ds.centres[i]
    rows = np.asarray(ds.tree.query_ball_point(origin, 7.5), dtype=np.int64)
    uv, z = ds.project(i, ds.xyz[rows])
    inside = (
        (z > 0.6) & (uv[:, 0] >= 2) & (uv[:, 0] < ds.w - 2) & (uv[:, 1] >= 2) & (uv[:, 1] < ds.h - 2)
    )
    rows, z, uv = rows[inside], z[inside], uv[inside]
    u, v = np.rint(uv).astype(int).T
    x, y = np.rint(uv / ds.step).astype(int).T
    if ds.mapping is not None:
        m = ds.mapping[i]
        cloud = ds.ply[i]["xyz"] @ m[:3, :3].T + m[:3, 3]
        depth = (cloud - origin) @ ds.rot[i, :, 2]
    else:
        depth = ds.depth[i]
    front = np.full(depth.shape, np.inf)
    np.minimum.at(front, (y, x), z)
    nearest = minimum_filter(front, size=3)[y, x]
    span = maximum_filter(depth, size=3) - minimum_filter(depth, size=3)
    gap = np.abs(depth[y, x] - z)
    ok = (span[y, x] < ds.jump) & (gap <= ds.tol) & (z <= nearest + 0.08)
    if ds.conf is not None:
        ok &= ds.conf[i, y, x] >= ds.qmin
    u, v = u[ok], v[ok]
    with Image.open(ds.frame_path(frame)) as im:
        colors = np.asarray(im.convert("RGB"))[v, u]
    return rows[ok], np.column_stack((u, v)), gap[ok], colors


def paint(ds, out):
    """Two passes avoid keeping all candidates in RAM for long clips."""
    dest = Path(out)
    dest.mkdir(parents=True, exist_ok=True)
    color = np.zeros((len(ds.xyz), 3), dtype=np.uint8)
    pixel = np.zeros((len(ds.xyz), 2), dtype=np.int32)
    image = np.zeros(len(ds.xyz), dtype=np.int32)
    error = np.full(len(ds.xyz), np.inf)
    agree = np.zeros(len(ds.xyz), dtype=np.int32)
    witness = np.zeros(len(ds.xyz), dtype=np.int32)
    ids = (np.flatnonzero(ds.ok) + 1).tolist()
    if not ids:
        raise ValueError("无核验通过的帧，不生成着色层")
    for f in ids:
        idx, uv, gap, rgb = visible(ds, f)
        pick = gap < error[idx]
        j = idx[pick]
        image[j] = f
        error[j] = gap[pick]
        color[j] = rgb[pick]
        pixel[j] = uv[pick]
    for f in ids:
        idx, uv, gap, rgb = visible(ds, f)
        match = np.max(np.abs(color[idx].astype(int) - rgb), axis=1) <= 36
        j = idx[match & (np.abs(image[idx] - f) >= 2)]
        agree[j] += 1
        witness[j] = f
    rows = np.flatnonzero(agree)
    np.savez(
        dest / "photo_source.npz",
        lidar_row=rows,
        image_id=image[rows],
        uv=pixel[rows],
        rgb=color[rows],
        gap_m=error[rows],
        other_views=agree[rows],
        witness_frame=witness[rows],
    )
    columns = [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("red", "u1"),
        ("green", "u1"),
        ("blue", "u1"),
        ("lidar_row", "<i4"),
        ("image_id", "<i4"),
        ("u", "<i4"),
        ("v", "<i4"),
        ("other_views", "<i4"),
    ]
    data = np.empty(len(rows), dtype=columns)
    for name, values in zip(
        data.dtype.names,
        [*ds.xyz[rows].T, *color[rows].T, rows, image[rows], *pixel[rows].T, agree[rows]],
    ):
        data[name] = values
    fields = {"<f4": "float", "u1": "uchar", "<i4": "int"}
    header = [
        "ply",
        "format binary_little_endian 1.0",
        "comment LiDAR surface, metres, Z up",
        "comment RGB from a verified source frame. This is a subset, not an occupancy map.",
        f"element vertex {len(rows)}",
    ]
    header.extend(f"property {fields[fmt]} {name}" for name, fmt in columns)
    with (dest / "photo_points.ply").open("wb") as fout:
        fout.write(("\n".join(header) + "\nend_header\n").encode("ascii"))
        data.tofile(fout)
    metrics = dict(
        site=ds.cfg["site"],
        map_id=ds.cfg["map_id"],
        lidar_points=len(ds.xyz),
        eligible_frames=len(ids),
        candidate_points=int((image > 0).sum()),
        colored_points=len(rows),
        rule=dict(
            radius_m=7.5,
            depth_gap_m=ds.tol,
            max_span_m=ds.jump,
            min_conf=ds.qmin,
            frame_separation=2,
            max_color_delta=36,
            occlusion_m=0.08,
        ),
    )
    write_json(dest / "photo_metrics.json", metrics)
    return metrics
