"""How the odometry gets through holes in the sensor data, measured on recordings.

    python -I -m realtime.benchmarks.dropout run.bag spin.bag --offset 0.0087 [--what both|imu|scan|link] [--set max_imu_hold=0.1]

A piece of the recording is left out while the robot walks or turns. The pose some seconds later is compared with the
one that the same run reaches without the hole, so no ground truth is needed. A run counts as recovered when both
differ by less than 10 cm and 3 degrees three seconds after the hole. `both` leaves out every scan that touches the hole.
`link` leaves out what would have arrived during it, as when the connection or the reading process is down: a scan
arrives when it ends, so the first one afterwards began without IMU data.
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.config import g1
from realtime.geometry import inv, rotation_angle

LEAD, AFTER = 7.0, 3.0         # recording before and after the hole [s]
_data: dict = {}               # shared with the workers by fork


def load(path: str) -> tuple[np.ndarray, list]:
    from realtime.sensors.bag import BagReplay

    imu, scans = [], []
    for e in BagReplay(path).events(("imu", "scan")):
        (imu if e.kind == "imu" else scans).append(e.data)
    return np.array(imu), scans


def track(imu: np.ndarray, scans: list, cfg, start: float, stop: float, hole: tuple[float, float] | None, what: str) -> list:
    """(time, pose, position sigma) of every registered scan in [start, stop]."""
    lio = _core.Lio(cfg)
    rows = imu[(imu[:, 0] >= start) & (imu[:, 0] <= stop + 0.05)]
    if hole and what != "scan":
        rows = rows[(rows[:, 0] < hole[0]) | (rows[:, 0] >= hole[1])]
    out, k = [], 0
    for s in scans:
        if s.t0 < start or s.t_end > stop:
            continue
        if hole and what != "imu" and s.t_end > hole[0] and (s.t_end if what == "link" else s.t0) < hole[1]:
            continue
        n = int(np.searchsorted(rows[:, 0], s.t_end + cfg.lidar_time_offset, "right")) + 1       # one sample more, for interpolation
        if n > k:
            lio.add_imu_batch(rows[k:n])
            k = n
        r = lio.process(s.t0, s.t_end, s.xyz, s.rel_time)
        if r.just_levelled:
            out.clear()
        if r.ok:
            out.append((r.t, np.asarray(r.T_world_imu).copy(), r.position_sigma, bool(r.rejected), r.ms_total, r.matched / max(1, r.points_match), r.normalized_rms))
    return out


def configuration(offset: float, overrides: list[str]):
    cfg = g1.core_config().lio
    cfg.lidar_time_offset = offset
    return apply_overrides(cfg, overrides)


def case(name: str, t: float, durations: tuple, what: str, offset: float, overrides: tuple) -> list[dict]:
    imu, scans = _data[name]
    cfg = configuration(offset, list(overrides))
    reference = {round(p[0], 3): p for p in track(imu, scans, cfg, t - LEAD, t + max(durations) + AFTER, None, what)}
    m = (imu[:, 0] >= t - 0.8) & (imu[:, 0] < t)
    turning = float(np.linalg.norm(imu[m, 1:4].mean(0)))
    out = []
    for d in durations:
        result = []
        for q in track(imu, scans, cfg, t - LEAD, t + d + AFTER, (t, t + d), what):
            p = reference.get(round(q[0], 3))
            if p is None or q[0] < t:
                continue
            D = inv(p[1]) @ q[1]
            result.append((q[0] - t - d, float(np.linalg.norm(D[:3, 3])), float(np.degrees(rotation_angle(D[:3, :3]))), q[2], q[3], q[4], q[5], q[6]))
        if not result:
            continue
        first, last = result[0], result[-1]
        late = [r for r in result if r[0] > 0.5]
        out.append({"bag": name, "t": round(t, 2), "hole_s": d, "turning_rad_s": round(turning, 2), "first_m": round(first[1], 3), "first_deg": round(first[2], 2),
                    "first_sigma_m": round(first[3], 3), "rejected": sum(r[4] for r in result), "ms_max": round(max(r[5] for r in result), 1), "end_m": round(last[1], 3), "end_deg": round(last[2], 2),
                    "matched": round(float(np.median([r[6] for r in late])), 3), "chi": round(float(np.median([r[7] for r in late])), 2),
                    "ok": last[1] < 0.10 and last[2] < 3.0})
    return out


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bags", nargs="+")
    p.add_argument("--offset", type=float, default=0.0, help="LiDAR stamp to IMU stamp [s]")
    p.add_argument("--what", choices=("both", "imu", "scan", "link"), default="both")
    p.add_argument("--holes", type=float, nargs="+", default=[0.1, 0.2, 0.4, 0.6, 1.0])
    p.add_argument("--every", type=float, default=3.0, help="distance between the holes of consecutive runs [s]")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    p.add_argument("--jobs", type=int, default=2)
    p.add_argument("--save", help="write every run to this JSON file")
    a = p.parse_args()
    jobs = []
    for b in a.bags:
        name = Path(b).stem
        _data[name] = imu, scans = load(b)
        first, last = scans[0].t0, scans[-1].t_end
        for t in np.arange(first + LEAD + 0.3, last - max(a.holes) - AFTER, a.every):
            jobs.append((name, float(t), tuple(a.holes), a.what, a.offset, tuple(a.set)))
    with ProcessPoolExecutor(a.jobs) as pool:
        rows = [r for part in pool.map(case, *zip(*jobs)) for r in part]
    for name in _data:
        for d in a.holes:
            x = [r for r in rows if r["bag"] == name and r["hole_s"] == d]
            bad = [r for r in x if not r["ok"]]
            e = np.array([[r["first_m"], r["first_deg"], r["end_m"], r["end_deg"]] for r in x])
            print(json.dumps({"bag": name, "hole_s": d, "runs": len(x), "recovered": len(x) - len(bad), "ms_max": max(r["ms_max"] for r in x), "first_scan_p50_p95": np.round(np.percentile(e[:, :2], [50, 95], 0), 3).tolist(),
                              "after_3s_p50_p95": np.round(np.percentile(e[:, 2:], [50, 95], 0), 3).tolist()}), flush=True)
    if a.save:
        Path(a.save).write_text(json.dumps(rows))


if __name__ == "__main__":
    main()
