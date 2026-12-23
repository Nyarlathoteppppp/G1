"""Odometry where LiDAR cannot see the motion: a corridor with blank walls and no visible end (synthetic).

    python -m realtime.benchmarks.degeneracy [--seeds 3] [--seconds 48] [--set degeneracy_ratio=0]

Compares: LiDAR + IMU with every measured direction trusted (degeneracy handling off), with the handling on,
and with leg odometry added. The leg velocity has a 3 % scale error and 5 cm/s noise; the filter is told the
uncertainty that fits real G1 walks (LegConfig). The IMU is ideal here apart from white noise and bias, so the
results without legs are far better than on a real robot: see blind_direction.py for real data.
"""
from __future__ import annotations

import argparse
import json

import numpy as np

from realtime import _core
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.config import g1
from realtime.geometry import inv
from realtime.localization.leg_odometry import LegConfig
from realtime.simulation.synthetic import SyntheticRun, walk
from realtime.simulation.world import World


def blank_corridor(features: bool = False, half: float = 48.0) -> World:
    w = World(name="blank")
    w.floor(-half, -1.2, half + 40, 1.2).wall(-half, -1.26, half + 40, -1.26).wall(-half, 1.26, half + 40, 1.26)
    w.box(-half, -1.3, 2.7, half + 40, 1.3, 2.8)
    if features:
        for x in np.arange(3, half + 30, 6.0):
            w.box(x, 1.0, 0, x + 0.4, 1.2, 1.2)
    return w


def evaluate(run: SyntheticRun, cfg: _core.LioConfig, legs: bool, seed: int = 0) -> dict:
    lio, rng = _core.Lio(cfg), np.random.default_rng(seed)
    k, est, gt, sigma, ignored, ms = 0, [], [], [], [], []
    for scan, T in zip(run.scans, run.truth):
        j = np.searchsorted(run.imu[:, 0], scan.t_end + 0.006)
        lio.add_imu_batch(run.imu[k:j])
        k = j
        if legs:
            i = min(len(run.velocity) - 1, np.searchsorted(run.velocity[:, 0], scan.t_end))
            v = run.velocity[max(0, i - 10):i + 1, 1:].mean(0) * 1.03 + rng.normal(0, 0.05, 3)
            lio.add_velocity(scan.t_end, v, LegConfig().sigma + LegConfig().sigma_scale * float(np.linalg.norm(v)))
        r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        if r.just_levelled:
            est.clear(), gt.clear(), sigma.clear(), ignored.clear()
        if r.ok:
            est.append(np.asarray(r.T_world_imu)), gt.append(T), sigma.append(r.position_sigma), ignored.append(r.ignored_directions), ms.append(r.ms_total)
    A = gt[0] @ inv(est[0])
    e = np.array([(A @ E)[:3, 3] - G[:3, 3] for E, G in zip(est, gt)])
    n = np.linalg.norm(e, axis=1)
    return {"path_m": round(float(np.linalg.norm(gt[-1][:3, 3] - gt[0][:3, 3])), 1), "end_error_m": round(float(n[-1]), 3), "max_error_m": round(float(n.max()), 3),
            "sigma_end_m": round(float(sigma[-1]), 3), "error_over_sigma_end": round(float(n[-1] / sigma[-1]), 1), "scans_without_axis": round(float(np.mean(np.array(ignored) > 0)), 2),
            "ms_p50": round(float(np.median(ms)), 2)}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--first-seed", type=int, default=0)
    ap.add_argument("--seconds", type=float, default=48.0)
    ap.add_argument("--features", action="store_true")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    for seed in range(a.first_seed, a.first_seed + a.seeds):
        run = walk(blank_corridor(a.features), a.seconds, seed=seed)
        for name, extra, legs in (("trust everything", ["degeneracy_ratio=0"], False), ("noise-aware", [], False), ("noise-aware + legs", [], True),
                                  ("trust everything + legs", ["degeneracy_ratio=0"], True)):
            cfg = apply_overrides(g1.core_config().lio, extra + a.set)
            print(json.dumps({"seed": seed, "features": a.features, "method": name, **evaluate(run, cfg, legs, seed)}), flush=True)


if __name__ == "__main__":
    main()
