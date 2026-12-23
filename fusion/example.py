"""Compute the office registration directly from two numeric clouds and fixed landmarks."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from alignment.floor import floor_frame, floor_similarity, foot

INPUTS = Path(__file__).resolve().parents[1] / "examples"


def align(lidar, visual, rgb, cameras, config):
    """Fit only to the labelled fit rows. Distances in the LiDAR frame are metres."""
    source_floor = floor_frame(visual, config["visual_floor"], 0.04)
    target_floor = floor_frame(lidar, config["lidar_floor"], 0.25)
    marks = config["landmarks"]
    source = visual[[m["visual_index"] for m in marks]]
    feet, counts = zip(*(foot(lidar, m["lidar_index"], target_floor) for m in marks))
    target = np.asarray(feet)
    fit = np.array([m["role"] == "fit" for m in marks])
    check = np.array([m["role"] == "check" for m in marks])
    scale, rotation, offset = floor_similarity(source[fit], target[fit], source_floor, target_floor)

    def transform(points):
        return scale * (points @ rotation.T) + offset

    predicted = transform(source)
    errors_cm = 100 * np.linalg.norm(predicted - target, axis=1)
    anchors = [
        dict(
            name=mark["name"],
            role=mark["role"],
            lidar=target[i].tolist(),
            visual=predicted[i].tolist(),
            error_cm=float(errors_cm[i]),
            support=counts[i],
        )
        for i, mark in enumerate(marks)
    ]
    stats = dict(
        scale_m_per_unit=scale,
        lidar_count=len(lidar),
        visual_count=len(visual),
        frame_count=len(cameras),
        visual_floor_support=source_floor[2],
        lidar_floor_support=target_floor[2],
        fit_count=int(fit.sum()),
        check_count=int(check.sum()),
        fit_rmse_cm=float(np.sqrt(np.mean(errors_cm[fit] ** 2))),
        check_rmse_cm=float(np.sqrt(np.mean(errors_cm[check] ** 2))),
        check_max_cm=float(np.max(errors_cm[check])),
    )
    forward = cameras[:, 1] @ rotation.T
    forward /= np.linalg.norm(forward, axis=1, keepdims=True)
    scene = dict(
        lidar=lidar,
        visual=transform(visual),
        rgb=rgb,
        trajectory=transform(cameras[:, 0]),
        forward=forward,
        stats=stats,
        anchors=anchors,
    )
    matrix = np.eye(4)
    matrix[:3, :3] = scale * rotation
    matrix[:3, 3] = offset
    return scene, matrix


def load_example(clouds=INPUTS / "office.npz", landmarks=INPUTS / "landmarks.json"):
    config = json.loads(landmarks.read_text(encoding="utf-8"))
    with np.load(clouds, allow_pickle=False) as raw:
        return align(
            raw["lidar_xyz_mm"].astype(float) / 1000,
            raw["visual_xyz"],
            raw["visual_rgb"],
            raw["cameras"],
            config,
        )


def export(scene, matrix, out):
    """Keep each sensor's own sampling. No row-wise or nearest-neighbour colour assignment."""
    out.mkdir(parents=True, exist_ok=True)
    report = {
        "source": "visual_xyz",
        "target": "static_lidar_m",
        "convention": "column vector, p_lidar = matrix_4x4 @ [x, y, z, 1]",
        "matrix_4x4": matrix.tolist(),
        "stats": scene["stats"],
    }
    (out / "transform.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    with (out / "residuals.csv").open("w", encoding="utf-8", newline="") as fp:
        writer = csv.writer(fp, lineterminator="\n")
        writer.writerow(
            [
                "name",
                "role",
                "returns",
                "lidar_x_m",
                "lidar_y_m",
                "lidar_z_m",
                "visual_x_m",
                "visual_y_m",
                "visual_z_m",
                "error_cm",
            ]
        )
        for a in scene["anchors"]:
            writer.writerow(
                [a["name"], a["role"], a["support"], *a["lidar"], *a["visual"], a["error_cm"]]
            )
    np.savez_compressed(
        out / "clouds.npz",
        lidar_xyz_m=scene["lidar"],
        visual_xyz_m=scene["visual"],
        visual_rgb=scene["rgb"],
        camera_centres_m=scene["trajectory"],
        camera_forward=scene["forward"],
    )
    cloud = np.empty(len(scene["visual"]), dtype=[("xyz", "<f4", (3,)), ("rgb", "u1", (3,))])
    cloud["xyz"], cloud["rgb"] = scene["visual"], scene["rgb"]
    with (out / "visual_in_lidar.ply").open("wb") as f:
        f.write(
            (
                "ply\nformat binary_little_endian 1.0\ncomment visual cloud in static LiDAR frame, metres\n"
                f"element vertex {len(cloud)}\nproperty float x\nproperty float y\nproperty float z\n"
                "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
            ).encode("ascii")
        )
        cloud.tofile(f)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clouds", type=Path, default=INPUTS / "office.npz")
    parser.add_argument("--landmarks", type=Path, default=INPUTS / "landmarks.json")
    parser.add_argument("--out", type=Path, default=Path("field/example"))
    args = parser.parse_args()
    scene, matrix = load_example(args.clouds, args.landmarks)
    export(scene, matrix, args.out)
    m = scene["stats"]
    print(f"雷达 {m['lidar_count']:,} 点，视觉 {m['visual_count']:,} 点，轨迹 {m['frame_count']} 帧")
    print(
        f"拟合 {m['fit_count']} 点 RMSE {m['fit_rmse_cm']:.2f} cm，"
        f"核验 {m['check_count']} 点 RMSE {m['check_rmse_cm']:.2f} cm，最大偏差 {m['check_max_cm']:.2f} cm"
    )
    print("视觉坐标 → 雷达米制坐标\n", matrix)
    print(args.out.resolve())


if __name__ == "__main__":
    main()
