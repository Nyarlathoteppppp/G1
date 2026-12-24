"""Odometry where LiDAR cannot see the motion (synthetic).

    python -m realtime.benchmarks.degeneracy blank|niche|hall|doors [--seeds 3] [--seconds 48] [--set degeneracy_ratio=0]

blank  corridor with blank walls and no visible end: nothing holds the position along it
niche  the same with door niches 12 cm deep every 4 m: little structure, but real
hall   only the floor within range: position and heading are free
doors  corridor with cupboards, easy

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
from realtime.geometry import inv, yaw_of
from realtime.localization.leg_odometry import LegConfig
from realtime.simulation.synthetic import SyntheticRun, walk
from realtime.simulation.world import Walker, World


# People who walk along with the robot, at a constant distance: the only things in a blank corridor that could tell the motion.
PEOPLE = {"follow": [(1.6, -0.3)], "crowd": [(1.6, -0.5), (2.2, 0.5), (-1.3, 0.2), (-2.0, -0.6)]}


def corridor(kind: str = "blank", half: float = 48.0) -> World:
    w = World(name=kind)
    if kind == "hall":
        return w.floor(-70, -70, 110, 70)
    w.floor(-half, -1.5, half + 40, 1.5).box(-half, -1.5, 2.7, half + 40, 1.5, 2.8)
    if kind == "niche":
        for side in (-1, 1):
            w.wall(-half, side * 1.38, half + 40, side * 1.38)                      # bottom of the niches
            for x in np.arange(-half, half + 40, 4.0) + (0.0 if side < 0 else 1.7):
                w.box(x + 0.9, min(side * 1.2, side * 1.32), 0, x + 4.0, max(side * 1.2, side * 1.32), 2.7)
                w.box(x, min(side * 1.2, side * 1.32), 2.1, x + 0.9, max(side * 1.2, side * 1.32), 2.7)
        return w
    w.wall(-half, -1.26, half + 40, -1.26).wall(-half, 1.26, half + 40, 1.26)
    if kind in PEOPLE:
        w.walkers = [Walker([p, p]) for p in PEOPLE[kind]]
    if kind == "doors":
        for x in np.arange(3, half + 30, 6.0):
            w.box(x, 1.0, 0, x + 0.4, 1.2, 1.2)
    return w


def evaluate(run: SyntheticRun, cfg: _core.LioConfig, legs: bool, seed: int = 0) -> dict:
    lio, rng = _core.Lio(cfg), np.random.default_rng(seed)
    k, est, gt, sigma, ignored, ms, lost = 0, [], [], [], [], [], 0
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
        lost += not r.ok
        if r.ok:
            est.append(np.asarray(r.T_world_imu)), gt.append(T), sigma.append(r.position_sigma), ignored.append(r.ignored_directions), ms.append(r.ms_total)
    A = gt[0] @ inv(est[0])
    D = [inv(G) @ A @ E for E, G in zip(est, gt)]
    n = np.array([np.linalg.norm(d[:3, 3]) for d in D])
    turn = np.degrees([yaw_of(G[:3, :3] @ d[:3, :3] @ G[:3, :3].T) for d, G in zip(D, gt)])
    s = np.array(sigma)
    # What the safety gate looks at: growth of the uncertainty within 5 s.
    growth = np.array([np.sqrt(max(0.0, s[i] ** 2 - (s[max(0, i - 50):i + 1] ** 2).min())) for i in range(len(s))])
    stop = int(np.argmax(growth > 0.8)) if (growth > 0.8).any() else None
    return {"path_m": round(float(np.linalg.norm(gt[-1][:3, 3] - gt[0][:3, 3])), 1), "end_error_m": round(float(n[-1]), 3), "max_error_m": round(float(n.max()), 3),
            "max_heading_error_deg": round(float(np.abs(turn).max()), 2), "sigma_end_m": round(float(s[-1]), 3), "error_over_sigma_end": round(float(n[-1] / s[-1]), 1),
            "error_at_stop_m": None if stop is None else round(float(n[stop]), 2), "scans_without_axis": round(float(np.mean(np.array(ignored) > 0)), 2),
            "scans_not_used": lost, "ms_p50": round(float(np.median(ms)), 2)}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scene", choices=["blank", "niche", "hall", "doors", *PEOPLE], nargs="?", default="blank")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--first-seed", type=int, default=0)
    ap.add_argument("--seconds", type=float, default=48.0)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--only", help="run only the methods with exactly this name")
    ap.add_argument("--variants", action="append", default=[], help="several sets of overrides on the same data: 'a=1,b=2'")
    a = ap.parse_args()
    for seed in range(a.first_seed, a.first_seed + a.seeds):
        run = walk(corridor(a.scene), a.seconds, seed=seed)
        for name, extra, legs in (("trust everything", ["degeneracy_ratio=0"], False), ("noise-aware", [], False), ("noise-aware + legs", [], True),
                                  ("trust everything + legs", ["degeneracy_ratio=0", "dispute_speed=0"], True)):
            if a.only and name != a.only:
                continue
            for v in a.variants or [""]:
                cfg = apply_overrides(g1.core_config().lio, extra + a.set + [x for x in v.split(",") if x])
                print(json.dumps({"seed": seed, "scene": a.scene, "method": name, **({"variant": v} if v else {}), **evaluate(run, cfg, legs, seed)}), flush=True)


if __name__ == "__main__":
    main()
