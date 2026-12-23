# /// script
# requires-python = ">=3.12"
# dependencies = ["numpy","scipy","pillow"]
# ///
"""Cross-clip consistency study. Never writes to a map or to the reviewed catalog."""

import argparse
from pathlib import Path

import numpy as np

from sitefusion.catalog import write_json
from sitefusion.data import Dataset, read_json
from sitefusion.geometry import fit, normalise_views


def on_face(K, rotation, controls, uv):
    """Rectify three observed pixels to a vertical plane defined by a horizontal edge.

    Use the two edge corners to fix offset and scale in each frame. The third
    point is never used to solve the correction. All three must be coplanar.
    """
    left, right = np.asarray(controls, dtype=float)
    length = np.linalg.norm(right - left)
    if length == 0 or not np.isclose(left[2], right[2]):
        raise ValueError("需要同一高度两处不同的边角")
    tangent = (right - left) / length
    up = np.array([0.0, 0.0, 1.0])
    normal = np.cross(tangent, up)
    rays = np.c_[uv, np.ones(3)] @ np.linalg.inv(K).T @ rotation.T
    cos = rays @ normal
    if np.any(np.isclose(cos, 0)) or not np.all(np.sign(cos) == np.sign(cos[0])):
        raise ValueError("平面与视线平行或穿越相机")
    plane = rays / cos[:, None]
    xy = plane @ tangent + 1j * (plane @ up)
    if np.isclose(abs(xy[1] - xy[0]), 0):
        raise ValueError("两端像素重合")
    relative = (xy[2] - xy[0]) / (xy[1] - xy[0]) * length
    target = left + tangent * relative.real + up * relative.imag
    return target, float(abs(cos[2]) / np.linalg.norm(rays[2]))


def run_pair(config):
    cfg = read_json(config)
    datasets = [Dataset(Path(config).parent / c["config"]) for c in cfg["clips"]]
    if len(datasets) != 2 or datasets[0].cfg["map_id"] != datasets[1].cfg["map_id"]:
        raise ValueError("两段必须在同一版雷达底图中")
    if datasets[0].cfg["site"] == datasets[1].cfg["site"]:
        raise ValueError("跨片核验需要两个不同的采集批次")
    controls = cfg["control_m"]
    results = []
    for feature, name in cfg["features"].items():
        entries = []
        for c, ds in zip(cfg["clips"], datasets):
            observations = []
            for row in c["observations"]:
                f = row["frame"]
                ds.frame_path(f)
                if not ds.ok[f - 1] or not all(row.get(k) for k in ("left", "right", feature)):
                    continue
                uv = [row[k] for k in ("left", "right", feature)]
                if any(not (0 <= x < ds.w and 0 <= y < ds.h) for x, y in uv[:2]):
                    raise ValueError(f"第 {f} 帧的控制端点不在原图内")
                flat, incidence = on_face(ds.k[f - 1], ds.rot[f - 1], controls, uv)
                observations.append(
                    dict(frame=f, uv=uv[-1], face_xyz_m=flat.tolist(), incidence_cos=incidence)
                )
            if len(observations) < 2:
                raise ValueError(f"{name} 缺少两张同时标有端点和目标的合格照片")
            marks = normalise_views(
                ds,
                [
                    dict(frame=o["frame"], uv=o["uv"], source="manual", state="accepted")
                    for o in observations
                ],
            )
            geo = fit(ds, marks)
            points = np.array([o["face_xyz_m"] for o in observations])
            centre = np.median(points, axis=0)
            distance, row = ds.tree.query(centre)
            entries.append(
                dict(
                    site=ds.cfg["site"],
                    projection_fit=geo,
                    observations=observations,
                    face_median_m=centre.tolist(),
                    face_spread_max_cm=float(100 * np.max(np.linalg.norm(points - centre, axis=1))),
                    nearest_lidar_row=int(row),
                    nearest_lidar_cm=float(100 * distance),
                    nearest_lidar_xyz_m=ds.xyz[row].tolist(),
                )
            )
        a, b = entries

        def gap(p, q):
            return float(100 * np.linalg.norm(np.subtract(p, q)))

        results.append(
            dict(
                name=name,
                id=feature,
                clips=entries,
                direct_difference_cm=gap(a["projection_fit"]["xyz"], b["projection_fit"]["xyz"]),
                face_difference_cm=gap(a["face_median_m"], b["face_median_m"]),
                snapped_difference_cm=gap(a["nearest_lidar_xyz_m"], b["nearest_lidar_xyz_m"]),
            )
        )
    return dict(
        map_id=datasets[0].cfg["map_id"],
        role="diagnostic_only",
        control_m=controls,
        navigation_goal=None,
        features=results,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="同一近似竖直平面上，比较两个片段的独立落点")
    parser.add_argument("config", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = run_pair(args.config)
    write_json(args.out, report)
    for item in report["features"]:
        print(
            item["name"],
            "直接拟合、端点参照、再取最近雷达点的跨片差距（厘米）",
            *[
                round(item[k], 2)
                for k in ("direct_difference_cm", "face_difference_cm", "snapped_difference_cm")
            ],
        )
