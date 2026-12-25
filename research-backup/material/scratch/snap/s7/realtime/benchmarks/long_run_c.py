"""Endurance on a real recording: a long walk of a G1 through the complete core, with loop closures, without a camera.

    python -m realtime.benchmarks.long_run long_corridor.bag [--imu-delay 0.0087] [--period 120] [--save map.npz]

Prints one line per period with the time of every stage and the memory of the maps, which must not grow with time but only with
the area seen. At the end the last keyframes are registered against the first ones: that is the error of the map where the robot
has come back, by odometry alone and with the loop closures. Works with the bags of HR2-KILO (/livox/lidar, /livox/imu, /g1/joint_state).
"""
from __future__ import annotations

import argparse
import json
import time

import numpy as np

from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, rotation_angle, transform
from realtime.runtime.core import RealtimeCore
from realtime.sensors.bag import BagReplay

TOPICS = {"/livox/imu": "imu", "/livox/lidar": "scan", "/g1/joint_state": "joints"}


def replay(bag: BagReplay, core: RealtimeCore, start: float = 0.0, stop: float | None = None):
    """Yields the core after every registered scan. Feet positions in these bags are given in the levelled axes of the body."""
    up = np.asarray(core.cfg.T_body_imu)[:3, :3]
    imu_until, waiting, k, background = -np.inf, [], 0, -np.inf
    for e in bag.events(("imu", "scan", "joints"), start, stop):
        if e.kind == "imu":
            core.on_imu(e.data[None])
            imu_until = e.data[0] - core.cfg.imu_delay
        elif e.kind == "joints":
            k += 1
            if k % 4 == 0:
                core.on_feet(e.data.t - core.cfg.imu_delay, e.data.position.reshape(2, 3) @ up, e.data.velocity.reshape(2, 3) @ up)
        else:
            waiting.append(e.data)
        while waiting and imu_until >= waiting[0].t_end:
            out = core.on_scan(waiting.pop(0))
            if out is None:
                continue
            if out.t - background > 0.5:
                background = out.t
                loop = core.background(out.t).get("loop")
                if loop is not None:
                    yield out, loop
                    continue
            yield out, None


def closure(core: RealtimeCore, key: str, first: int = 8, last: int = 4) -> dict | None:
    """Correction that the last keyframes need to fit the first ones."""
    frames = core.backend.keyframes
    if len(frames) < 4 * (first + last):
        return None
    sub = _core.Submap()
    for f in frames[:first]:
        sub.add(f.points(), getattr(f, key))
    T = getattr(frames[-1], key)
    cloud = np.concatenate([transform(inv(T) @ getattr(f, key), f.points()) for f in frames[-last:]])
    c = _core.AlignConfig()
    c.gate_initial, c.max_iterations = 2.0, 60
    r = sub.align(cloud, T, c)
    D = inv(T) @ np.asarray(r.T)
    return {"correction_m": round(float(np.linalg.norm(D[:3, 3])), 3), "turn_deg": round(float(np.degrees(rotation_angle(D[:3, :3]))), 3), "inliers": round(float(r.inlier_ratio), 3)}


def rss_mb() -> float:
    with open("/proc/self/statm") as f:
        return int(f.read().split()[1]) * 4096 / 1e6


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--stop", type=float, default=None)
    ap.add_argument("--imu-delay", type=float, default=0.0087)
    ap.add_argument("--period", type=float, default=120.0)
    ap.add_argument("--save", default=None, help="keyframe poses and map points (.npz)")
    a = ap.parse_args()
    cfg = g1.core_config()
    cfg.imu_delay = a.imu_delay
    cfg.backend.min_correction = 0.03
    cfg.clear_static_map = False
    core = RealtimeCore(cfg)
    loops, t0, mark, way, last, wall = [], None, None, 0.0, None, time.perf_counter()
    for out, loop in replay(BagReplay(a.bag, topics=TOPICS), core, a.start, a.stop):
        if not out.lio.levelled:
            continue
        p = np.asarray(out.lio.T_world_imu)[:3, 3]
        t0 = out.t if t0 is None else t0
        mark = out.t if mark is None else mark
        if last is None or np.linalg.norm(p - last) > 0.2:
            way, last = way + (0.0 if last is None else float(np.linalg.norm(p - last))), p
        if loop is not None:
            loops.append((out.t - t0, loop))
            if loop.accepted:
                print(json.dumps({"loop_at_s": round(out.t - t0, 1), "frames": [loop.i, loop.j], "shift_m": round(loop.shift, 3), "turn_deg": round(np.degrees(loop.rotation), 2),
                                  "inliers": round(loop.inlier_ratio, 3), "weakest": round(loop.localizability, 4)}), flush=True)
        if out.t - mark >= a.period:
            mark = out.t
            s = core.lat.summary()["stages_ms"]
            print(json.dumps({"t_s": round(out.t - t0), "way_m": round(way, 1), "keyframes": len(core.backend.keyframes), "voxels": len(core.color),
                              "map_mb": round(core.map.nbytes / 1e6, 1), "lio_map_mb": round(out.lio.map_bytes / 1e6, 1), "rss_mb": round(rss_mb()),
                              "ms_p50_p95_max": {k: [v["p50"], v["p95"], v["max"]] for k, v in s.items()}}), flush=True)
    before, after = closure(core, "T_odom_imu"), closure(core, "T_map_imu")
    s = core.lat.summary()
    print(json.dumps({"bag": a.bag.split("/")[-1], "seconds": round(out.t - t0), "way_m": round(way, 1), "keyframes": len(core.backend.keyframes),
                      "loops_tried": len(loops), "loops_accepted": sum(bool(l.accepted) for _, l in loops), "map_moved": core.lat.summary()["stages_ms"].get("loop_apply", {}).get("n", 0), "closure_odometry": before, "closure_map": after,
                      "sigma_to_start_m": round(float(core.backend.relative_sigma()[0]), 3), "voxels": len(core.color), "map_mb": round(core.map.nbytes / 1e6, 1),
                      "rss_mb": round(rss_mb()), "events": s["events"], "ms_p50_p95_p99_max": {k: [v["p50"], v["p95"], v["p99"], v["max"]] for k, v in s["stages_ms"].items()},
                      "wall_s": round(time.perf_counter() - wall)}))
    if a.save:
        c = core.color.extract()
        np.savez(a.save, xyz=c["xyz"], hits=c["hits"], odom=np.array([k.T_odom_imu for k in core.backend.keyframes]), map=np.array([k.T_map_imu for k in core.backend.keyframes]),
                 t=np.array([k.t for k in core.backend.keyframes]))


if __name__ == "__main__":
    main()
