"""Register an exported visual PLY to a metric LiDAR map using paired 3D landmarks."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from alignment.align import errors, robust
from plyfile import PlyData, PlyElement


def xyz(vertices):
    return np.column_stack([vertices[k] for k in "xyz"])


def pick(points, anchors, prefix):
    idx, coord = prefix + "_index", prefix + "_xyz"
    if all(idx in a and coord not in a for a in anchors):
        rows = [a[idx] for a in anchors]
        # NumPy accepts negative indices, which would silently pick a different landmark.
        if any(type(i) is not int or i < 0 or i >= len(points) for i in rows):
            raise ValueError(f"{idx} 应为 0 到 {len(points) - 1} 的整数点号")
        selected = np.asarray(points[rows], dtype=float)
    elif all(coord in a and idx not in a for a in anchors):
        selected = np.asarray([a[coord] for a in anchors], dtype=float)
    else:
        raise ValueError(f"同一份点云应统一用 {idx} 或 {coord}，不能混用")
    if selected.shape != (len(anchors), 3) or not np.isfinite(selected).all():
        raise ValueError(f"{prefix} 每个地标应有三个有效坐标")
    if len(np.unique(selected, axis=0)) != len(anchors):
        raise ValueError(f"{prefix} 存在重复点，拟合和核验请各用独立地标")
    return selected


def write_visual(path, vertices, positions):
    # Keep point order and observed attributes. Faces and frame-dependent normals are not copied.
    fields = [k for k in ("red", "green", "blue", "confidence") if k in vertices.dtype.names]
    dtype = [(k, "<f4") for k in "xyz"] + [(k, vertices.dtype[k]) for k in fields]
    data = np.empty(len(vertices), dtype=dtype)
    for k, values in zip("xyz", positions.T):
        data[k] = values
    for k in fields:
        data[k] = vertices[k]
    PlyData([PlyElement.describe(data, "vertex")], byte_order="<").write(str(path))


def register(lidar, visual, pairs, out):
    """Use only fit landmarks for Sim(3), retaining every check for reporting."""
    cfg = json.loads(pairs.read_text(encoding="utf-8"))
    anchors = cfg["anchors"]
    if len({a["name"] for a in anchors}) != len(anchors):
        raise ValueError("地标名称重复，每个地标仅填写一次")
    if any(a["role"] not in ("fit", "check") for a in anchors):
        raise ValueError("地标 role 仅支持 fit/check")
    fit = np.array([a["role"] == "fit" for a in anchors], dtype=bool)
    if fit.all():
        raise ValueError("需要独立的 check 地标")
    tol = float(cfg.get("fit_tol_m", 0.12))
    if not np.isfinite(tol) or tol <= 0:
        raise ValueError("fit_tol_m 应为正的米制距离")

    if lidar.suffix.lower() == ".npy":
        target = np.load(lidar, mmap_mode="r")
        if target.ndim != 2 or target.shape[1] < 3:
            raise ValueError("雷达 NPY 前三列应为以米为单位的 X、Y、Z")
        target = target[:, :3]
    else:
        target = xyz(PlyData.read(str(lidar), mmap="r")["vertex"].data)
    vertices = PlyData.read(str(visual), mmap="r")["vertex"].data
    source = xyz(vertices)
    x = pick(source, anchors, "visual")
    y = pick(target, anchors, "lidar")
    transform, mask = robust(x[fit], y[fit], tol)
    inliers = np.zeros(len(fit), dtype=bool)
    inliers[fit] = mask
    matrix = np.eye(4)
    matrix[:3, :3] = transform.scale * transform.R
    matrix[:3, 3] = transform.t
    cm = 100 * errors(transform, x, y)
    stats = {
        "lidar_count": len(target),
        "visual_count": len(vertices),
        "fit_count": int(fit.sum()),
        "fit_inlier_count": int(mask.sum()),
        "fit_inlier_rmse_cm": float(np.sqrt(np.mean(cm[inliers] ** 2))),
        "check_count": int((~fit).sum()),
        "check_rmse_cm": float(np.sqrt(np.mean(cm[~fit] ** 2))),
        "check_max_cm": float(cm[~fit].max()),
    }
    report = {
        "source": visual.name,
        "target": lidar.name,
        "convention": "column vector, p_lidar_m = matrix_4x4 @ [x, y, z, 1]",
        "matrix_4x4": matrix.tolist(),
        "scale_m_per_unit": transform.scale,
        "fit_tol_m": tol,
        "stats": stats,
    }
    out.mkdir(parents=True, exist_ok=False)
    (out / "transform.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8"
    )
    with (out / "residuals.csv").open("w", encoding="utf-8", newline="") as f:
        csv_out = csv.writer(f, lineterminator="\n")
        csv_out.writerow(
            [
                "name",
                "role",
                "visual_index",
                "lidar_index",
                "fit_inlier",
                "source_x",
                "source_y",
                "source_z",
                "lidar_x_m",
                "lidar_y_m",
                "lidar_z_m",
                "visual_x_m",
                "visual_y_m",
                "visual_z_m",
                "error_cm",
            ]
        )
        predicted = transform.apply(x)
        for i, a in enumerate(anchors):
            csv_out.writerow(
                [
                    a["name"],
                    a["role"],
                    a.get("visual_index", ""),
                    a.get("lidar_index", ""),
                    int(inliers[i]) if fit[i] else "",
                    *x[i],
                    *y[i],
                    *predicted[i],
                    cm[i],
                ]
            )
    write_visual(out / "visual_in_lidar.ply", vertices, transform.apply(source))
    return stats


def main():
    p = argparse.ArgumentParser(description="用人工配对的三维地标，将视觉点云配准到雷达坐标系")
    p.add_argument("lidar", type=Path, help="以米为单位的雷达 PLY 或 N×3/N×4 NPY")
    p.add_argument("visual", type=Path, help="视频重建的 PLY")
    p.add_argument("pairs", type=Path, help="含 fit/check 点号或三维坐标的 JSON")
    p.add_argument("--out", type=Path, required=True, help="本次结果的新目录")
    args = p.parse_args()
    try:
        stats = register(**vars(args))
    except (ValueError, KeyError, OSError) as exc:
        p.error(str(exc))
    print(f"拟合内点 {stats['fit_inlier_count']} / {stats['fit_count']}")
    print(
        f"核验 {stats['check_count']} 点，三维 RMSE {stats['check_rmse_cm']:.2f} cm，"
        f"最大偏差 {stats['check_max_cm']:.2f} cm"
    )
    print(args.out.resolve())


if __name__ == "__main__":
    main()
