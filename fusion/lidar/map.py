# /// script
# requires-python = ">=3.12"
# dependencies = ["numpy","scipy","pybind11","cmeel-eigen","pillow"]
# ///
"""Build a local metric map from two offline G1 livox_frame capture files."""

import argparse
import json
import os
from pathlib import Path
import time

for k in (
    "OPENBLAS_NUM_THREADS",
    "OMP_NUM_THREADS",
    "MKL_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
    "NUMEXPR_NUM_THREADS",
):
    os.environ[k] = "1"
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation
from capture import Flight, align_up
from overview import preview
from estimate import native, solve, combine, aggregate


def stats(a):
    return dict(
        zip(("min", "p50", "p90", "p95", "max"), np.percentile(a, [0, 50, 90, 95, 100]).tolist())
    )


def write_json(path, obj):
    path.write_text(
        json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf8"
    )


def floor_matrix(xyz):
    """Regress the approximately horizontal floor in the gravity-initialized map."""
    a = xyz[abs(xyz[:, 2]) < 0.085, :3]
    for _ in range(5):
        D = np.column_stack([a[:, :2], np.ones(len(a))])
        A, _, rank, _ = np.linalg.lstsq(D, a[:, 2], rcond=None)
        if rank < 3:
            raise ValueError("预期地面处缺少可拟合的点，请核对起始高度、倒装方式和静止段")
        err = a[:, 2] - a[:, :2] @ A[:2] - A[2]
        a = a[abs(err) < 0.029]
    m = np.eye(4)
    m[:3, :3] = align_up(np.array([-A[0], -A[1], 1.0]))
    m[2, 3] = -A[2] * m[2, 2]
    residual = a[:, :3] @ m[2, :3] + m[2, 3]
    return m, dict(plane_z_ax_by_c=A.tolist(), inlier_voxels=len(a), abs_residual_m=stats(abs(residual)))


def start_frame(level, R0, t0, origin):
    """Orient map +X using the horizontal projection of the first lidar +X."""
    x = level[:3, :3] @ R0[:, 0]
    m = np.eye(4)
    m[:3, :3] = Rotation.from_euler("z", -np.arctan2(x[1], x[0])).as_matrix()
    M = m @ level
    base = M[:3, :3] @ t0
    M[:2, 3] = -base[:2]
    if origin == "sensor":
        M[2, 3] = -base[2]
    return M


def transform(points, M):
    return points @ M[:3, :3].T + M[:3, 3]


def path_length(t, p):
    sample = np.arange(t[0], t[-1], 0.5)
    xy = np.array([np.interp(sample, t, col) for col in p[:, :2].T])
    return float(np.linalg.norm(np.diff(gaussian_filter1d(xy, 1, axis=1), axis=1), axis=0).sum())


def save(output, cloud, used, nvox, pose, a, b, cfg, info):
    mobile = cloud[:, :4].copy()
    support = cloud[:, 4:].astype("i4")
    level, floor = floor_matrix(mobile)
    ground = start_frame(level, pose["R"][0], pose["t"][0], "ground")
    sensor = start_frame(level, pose["R"][0], pose["t"][0], "sensor")
    M = ground if cfg["origin"] == "ground" else sensor
    floor["z_m"] = float(M[2, 3] - ground[2, 3])
    mobile[:, :3] = transform(mobile[:, :3], M)
    pose["R"] = M[:3, :3] @ pose["R"]
    pose["t"] = transform(pose["t"], M)
    pose["v"] = pose["v"] @ M[:3, :3].T
    pose["returns_used"] = used
    pose["diag_forward"] = a["diag"]
    pose["diag_reverse"] = b["diag"]
    t = pose["times"]
    p = pose["t"]
    j0 = int(np.searchsorted(t, cfg["compare_from_s"]))
    spread = np.linalg.svd((p[j0:] - p[j0:].mean(0)) / np.sqrt(len(t) - j0), compute_uv=False)

    def diagnostic(solution):
        q = solution["diag"]
        q = q[q[:, 0] > 0]
        return dict(
            accepted_fraction=stats(q[:, 2] / q[:, 0]),
            plane_rms_m=stats(q[:, 3]),
            correction_m=stats(q[:, 4]),
            initial_height_m=float(solution["initial_height_m"]),
            initial_floor_points=int(solution["initial_floor_points"]),
        )

    metrics = dict(
        config=cfg,
        input=info,
        scans=len(t),
        time_s=float(np.ptp(t)),
        voxel_m=cfg["voxel_m"],
        min_observations_in_distinct_scans=cfg["min_scans"],
        total_voxels=nvox,
        mobile_pts=len(mobile),
        returns_in_bounds=int(used.sum()),
        smoothed_2d_path_m=path_length(t, p),
        first_lidar_position_m=p[0].tolist(),
        trajectory_bounds_m=[p.min(0).tolist(), p.max(0).tolist()],
        stationary_path_span_m=np.ptp(p[t < cfg["stationary_s"]], axis=0).tolist(),
        floor=floor,
        forward=diagnostic(a),
        reverse=diagnostic(b),
        forward_vs_reverse_m=stats(pose["pos_diff"]),
        forward_vs_reverse_deg=stats(pose["ang_diff"]),
        alignment_first_scan=j0,
        alignment_path_rms_axes_m=spread.tolist(),
        coordinate_frame="right-handed metres; +Z up, +X projected first scan local +X, origin "
        + cfg["origin"],
        T_internal_to_map=M.tolist(),
        T_map_to_sensor_origin=(sensor @ np.linalg.inv(M)).tolist(),
        T_map_to_ground_origin=(ground @ np.linalg.inv(M)).tolist(),
    )
    np.save(output / "mobile.npy", mobile)
    np.save(output / "support.npy", support)
    np.savez(output / "poses.npz", **pose)
    np.savetxt(
        output / "trajectory.csv",
        np.column_stack(
            [
                np.arange(len(t)),
                t,
                p,
                Rotation.from_matrix(pose["R"]).as_quat(),
                pose["pos_diff"],
                pose["ang_diff"],
            ]
        ),
        delimiter=",",
        fmt=["%d"] + ["%.8f"] * 10,
        header="scan_zero_based,t_center_s,x_m,y_m,z_m,qx,qy,qz,qw,reverse_difference_m,reverse_angle_deg",
        comments="",
    )
    preview(output / "top.png", mobile, p, floor["z_m"])
    return metrics


def verify(output, metrics):
    m = np.load(output / "mobile.npy", mmap_mode="r")
    support = np.load(output / "support.npy", mmap_mode="r")
    Q = np.load(output / "poses.npz")
    n = metrics["scans"]
    assert m.shape == (len(support), 4) and support.shape[1] == 4
    assert np.isfinite(m).all() and np.isfinite(Q["R"]).all()
    assert np.all(support[:, 0] >= support[:, 1]) and np.all(
        support[:, 1] >= metrics["min_observations_in_distinct_scans"]
    )
    assert np.all(support[:, 2] >= 0) and np.all(support[:, 3] < n)
    assert np.all(support[:, 3] - support[:, 2] + 1 >= support[:, 1])
    assert Q["R"].shape == (n, 3, 3) and Q["t"].shape == (n, 3) and np.all(np.diff(Q["times"]) > 0)
    assert np.allclose(np.linalg.det(Q["R"]), 1.0, atol=1e-7)
    assert np.allclose(Q["t"][0, :2], 0, atol=1.0e-8)
    assert Q["R"][0, 0, 0] > 0 and abs(Q["R"][0, 1, 0]) < 1.0e-8
    assert np.allclose(
        transform(Q["t"][0], np.asarray(metrics["T_map_to_sensor_origin"])), 0, atol=1.0e-7
    )
    csv = np.loadtxt(output / "trajectory.csv", delimiter=",", skiprows=1)
    assert np.max(np.abs(Q["t"] - csv[:, 2:5])) < 1.0e-7
    return dict(
        validated_map_rows=len(m),
        validated_poses=n,
        support_range=stats(support[:, 1]),
        initial_lidar_xyz_m=Q["t"][0].tolist(),
        initial_lidar_axis_x=Q["R"][0, :, 0].tolist(),
    )


def run(args):
    start = time.monotonic()
    output = Path(args.output)
    output.mkdir(exist_ok=True, parents=True)
    cfg = {k: v for k, v in vars(args).items() if k not in ("input", "output", "inspect")}
    if cfg["compare_from_s"] is None:
        cfg["compare_from_s"] = args.stationary_s
    a = Flight(args.input, args.stationary_s, args.imu_delay_ms)
    try:
        print(json.dumps(a.info, ensure_ascii=False, indent=2), flush=True)
        if args.inspect:
            write_json(output / "capture.json", dict(input=a.info, config=cfg))
            return
        solver = native(output)
        f = solve(a, solver, args.height_m, 2600, 0.18)
        r = solve(a, solver, args.height_m, 3200, 0.18, True)
        pose = combine(f, r, cfg["compare_from_s"])
        cloud, used, nvox = aggregate(a, solver, pose, args.voxel_m, args.min_scans)
        metrics = save(output, cloud, used, nvox, pose, f, r, cfg, a.info)
    finally:
        a.close()
    check = verify(output, metrics)
    metrics["elapsed_s"] = time.monotonic() - start
    write_json(output / "metrics.json", metrics)
    write_json(output / "verification.json", check)
    print(json.dumps(check, indent=2), flush=True)
    print("地图输出", output, "耗时", round(metrics["elapsed_s"], 2), "秒", flush=True)


def arguments():
    p = argparse.ArgumentParser(description="G1 已录制 MID-360 点云和 IMU 的本机离线建图")
    p.add_argument("--input", type=Path, required=True, help="只读取 cloud.cdrbin、imu.cdrbin 的目录")
    p.add_argument("--output", type=Path, required=True, help="输出目录，会更新同名派生文件")
    p.add_argument("--stationary-s", type=float, required=True, help="首帧时间起已经确认静止的时长，秒")
    p.add_argument(
        "--imu-delay-ms", type=float, required=True, help="按雷达测量时间加此偏移查询 IMU，毫秒"
    )
    p.add_argument("--height-m", type=float, required=True, help="初始雷达离地高度，米")
    p.add_argument("--compare-from-s", type=float, help="正反向解刚体配准起算秒数，默认静止时段结束")
    p.add_argument("--voxel-m", type=float, default=0.025, help="导出体素边长，默认 0.025 米")
    p.add_argument("--min-scans", type=int, default=4, help="至少几个不同扫描帧有回波，默认 4")
    p.add_argument(
        "--origin",
        choices=["ground", "sensor"],
        default="ground",
        help="原点在首帧地面投影或首帧传感器中心",
    )
    p.add_argument("--inspect", action="store_true", help="只核查消息、时间和静止段，输出 capture.json")
    args = p.parse_args()
    if min(args.voxel_m, args.height_m, args.stationary_s, args.min_scans) <= 0:
        p.error("高度、静止时长、体素边长和帧数需为正")
    return args


if __name__ == "__main__":
    run(arguments())
