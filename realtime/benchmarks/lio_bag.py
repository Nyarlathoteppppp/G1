"""Odometry on a recorded bag without trajectory ground truth, scored by its own consistency.

    python -m realtime.benchmarks.lio_bag run.bag [--offset 0.0087] [--split 2] [--set accel_noise=0.2]

Three independent measures that need no motion capture:
  closure    the scans at the end are registered against a map of the first seconds; the correction is
             the drift, provided that the robot returned to the same room
  floor      height of the floor under the robot over time; a building has flat floors, so slow
             variation is vertical drift and tilt error
  thickness  residual of small planar patches of the accumulated map, that is how sharp the walls are
"""
from __future__ import annotations

import argparse
import json

import numpy as np

from realtime import _core
from realtime.config import g1
from realtime.geometry import transform
from realtime.sensors.bag import BagReplay


def apply_overrides(cfg, items: list[str]):
    m = cfg.map
    for item in items:
        key, value = item.split("=", 1)
        target = m if key.startswith("map.") else cfg
        name = key.removeprefix("map.")
        current = getattr(target, name)
        setattr(target, name, value.lower() == "true" if isinstance(current, bool) else type(current)(json.loads(value)))
    cfg.map = m
    return cfg


def run(events, cfg: _core.LioConfig, split: int = 1, keep_every: int = 1):
    """Feeds IMU rows and scans in time order. Returns the filter, poses, statistics and kept clouds."""
    lio = _core.Lio(cfg)
    poses, stats, clouds, pending = [], [], [], []
    imu_until = -np.inf

    def step(part):
        r = lio.process(part.t0, part.t_end, part.xyz, part.rel_time)
        if r.just_levelled:
            poses.clear(), clouds.clear()
        if r.ok:
            poses.append((r.t, np.asarray(r.T_world_imu).copy()))
            stats.append((r.t, r.ms_total, r.matched / max(1, r.points_match), r.residual_rms, r.normalized_rms, r.clipped_imu, float(np.max(r.localizability))))
            if len(stats) % keep_every == 0:
                clouds.append((len(poses) - 1, lio.last_points_imu().copy()))

    for e in events:
        if e.kind == "imu":
            lio.add_imu_batch(e.data[None])
            imu_until = e.data[0]
        else:
            pending += e.data.split(split)
        while pending and imu_until >= pending[0].t_end + cfg.lidar_time_offset:
            step(pending.pop(0))
    return lio, poses, np.array(stats), clouds


def floor_profile(poses, clouds, sensor_height: float) -> np.ndarray:
    """(t, x, y, z of the floor below the robot, tilt of the floor plane in degrees)."""
    out = []
    for i, pts in clouds:
        t, T = poses[i]
        w = transform(T, pts)
        d = w - T[:3, 3]
        m = (np.linalg.norm(d[:, :2], axis=1) < 3.0) & (np.abs(d[:, 2] + sensor_height) < 0.25)
        f = w[m]
        if len(f) < 150:
            continue
        for _ in range(3):
            A = np.column_stack([f[:, 0] - T[0, 3], f[:, 1] - T[1, 3], np.ones(len(f))])
            c, *_ = np.linalg.lstsq(A, f[:, 2], rcond=None)
            e = f[:, 2] - A @ c
            f = f[np.abs(e) < max(0.02, 2.0 * np.median(np.abs(e)))]
        out.append((t, T[0, 3], T[1, 3], c[2], np.degrees(np.arctan(np.hypot(c[0], c[1])))))
    return np.array(out)


def map_thickness(poses, clouds, samples: int = 1500, radius: float = 0.12, seed: int = 0, limit: int = 1_500_000) -> dict:
    """Spread of the accumulated points across small planar patches. Points from the whole run are mixed, so
    drift between passes thickens the walls."""
    from scipy.spatial import cKDTree

    rng = np.random.default_rng(seed)
    keep = min(1.0, limit / max(1, sum(len(p) for _, p in clouds)))
    w = np.concatenate([transform(poses[i][1], p[rng.random(len(p)) < keep]) for i, p in clouds])
    tree, th = cKDTree(w), []
    for q in w[rng.choice(len(w), min(samples, len(w)), replace=False)]:
        n = tree.query_ball_point(q, radius)
        if len(n) < 25:
            continue
        ev = np.linalg.eigvalsh(np.cov(w[n].T))
        if ev[1] > 9 * ev[0] and ev[1] > 0.15 * ev[2]:  # a patch, neither an edge nor a cluster
            th.append(np.sqrt(ev[0]))
    th = np.array(th) * 1e3
    return {"points": len(w), "patches": len(th), "p50_mm": round(float(np.median(th)), 2), "p90_mm": round(float(np.percentile(th, 90)), 2)}


def closure(poses, clouds, first_s: float = 3.0, last_s: float = 1.5) -> dict:
    """Pose correction that the last scans need to fit the map of the first seconds."""
    t0, t1 = poses[0][0], poses[-1][0]
    a = np.concatenate([transform(poses[i][1], p) for i, p in clouds if poses[i][0] < t0 + first_s])
    b = np.concatenate([transform(poses[i][1], p) for i, p in clouds if poses[i][0] > t1 - last_s])
    sub = _core.Submap()
    sub.add(a.astype(np.float32))
    c = poses[-1][1][:3, 3]
    q = _core.voxel_filter((b - c).astype(np.float32), 0.15)
    guess = np.eye(4)
    guess[:3, 3] = c
    r = sub.align(q, guess)
    D = np.asarray(r.T)
    return {"distance_to_start_m": round(float(np.linalg.norm(c - poses[0][1][:3, 3])), 2), "inlier_ratio": round(float(r.inlier_ratio), 3), "rmse_mm": round(float(r.rmse) * 1e3, 1),
            "correction_cm": np.round((D[:3, 3] - c) * 100, 2).tolist(), "norm_cm": round(float(np.linalg.norm(D[:3, 3] - c)) * 100, 2),
            "rot_deg": round(float(np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1)))), 3)}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--offset", type=float, default=0.0, help="LiDAR stamp to IMU stamp [s]")
    ap.add_argument("--split", type=int, default=1)
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--stop", type=float, default=None)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--save", default=None)
    a = ap.parse_args()
    cfg = g1.core_config().lio
    cfg.lidar_time_offset = a.offset
    apply_overrides(cfg, a.set)
    bag = BagReplay(a.bag)
    lio, poses, st, clouds = run(bag.events(("imu", "scan"), a.start, a.stop), cfg, a.split, keep_every=max(1, a.split))
    p = np.array([T[:3, 3] for _, T in poses])
    if a.save:
        np.savez(a.save, t=np.array([t for t, _ in poses]), T=np.array([T for _, T in poses]), stats=st,
                 cloud=_core.voxel_filter(np.concatenate([transform(poses[i][1], q) for i, q in clouds[::3]]).astype(np.float32), 0.05))
    fl = floor_profile(poses, clouds, g1.core_config().sensor_height)
    ms = st[:, 1]
    print(json.dumps({
        "bag": bag.path.name, "scans": len(st), "path_m": round(float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()), 1),
        "extent_m": np.round(np.ptp(p, axis=0), 2).tolist(), "closure": closure(poses, clouds),
        "floor_cm": {"std": round(float(fl[:, 3].std() * 100), 2), "range": round(float(np.ptp(fl[:, 3]) * 100), 2),
                     "end_minus_start": round(float((fl[-10:, 3].mean() - fl[:10, 3].mean()) * 100), 2), "tilt_deg_p50": round(float(np.median(fl[:, 4])), 2)} if len(fl) > 20 else None,
        "thickness": map_thickness(poses, clouds), "match_ratio_p5": round(float(np.percentile(st[:, 2], 5)), 3),
        "residual_mm_p50": round(float(np.median(st[:, 3]) * 1e3), 1), "clipped_imu": int(st[:, 5].sum()),
        "ms_p50_p95_p99_max": np.round(np.r_[np.percentile(ms, [50, 95, 99]), ms.max()], 2).tolist()}, ensure_ascii=False))


if __name__ == "__main__":
    main()
