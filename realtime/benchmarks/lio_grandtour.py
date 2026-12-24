"""Runs the odometry on a GrandTour mission and scores it against the Leica prism track.

    python -m realtime.benchmarks.lio_grandtour /path/to/2024-11-11-16-14-23 [--split 2] [--set accel_noise=0.2]
"""
from __future__ import annotations

import argparse
import json
import time

import numpy as np

from realtime import _core
from realtime.benchmarks.trajectory import prism_error
from realtime.sensors.grandtour import GrandTourMission


def make_config(mission: GrandTourMission, overrides: list[str]) -> _core.LioConfig:
    cfg = _core.LioConfig()
    cfg.T_imu_lidar = mission.T_imu_lidar
    m = cfg.map
    for item in overrides:
        key, value = item.split("=", 1)
        target = m if key.startswith("map.") else cfg
        name = key.removeprefix("map.")
        current = getattr(target, name)
        setattr(target, name, type(current)(json.loads(value)) if not isinstance(current, bool) else value.lower() == "true")
    cfg.map = m
    return cfg


def run(mission: GrandTourMission, cfg: _core.LioConfig, split: int = 1, start: int = 0, stop: int | None = None):
    lio = _core.Lio(cfg)
    imu = mission.imu()
    k = 0
    t, T, rows = [], [], []
    for scan in mission.scans(start, stop):
        for part in scan.split(split):
            j = np.searchsorted(imu[:, 0], part.t_end + cfg.lidar_time_offset + 0.006)
            lio.add_imu_batch(imu[k:j])
            k = j
            r = lio.process(part.t0, part.t_end, part.xyz, part.rel_time)
            if r.just_levelled:
                t.clear(), T.clear()  # earlier poses were in the provisional, tilted frame
            if not r.ok:
                continue
            t.append(r.t), T.append(r.T_world_imu)
            rows.append([r.t, r.ms_total, r.ms_propagate, r.ms_undistort, r.ms_match, r.ms_map, r.matched, r.points_match,
                         r.iterations, r.residual_rms, r.normalized_rms, *r.localizability, r.clipped_imu, r.map_cells,
                         r.map_bytes, *r.gyro_bias, *r.accel_bias, *r.gravity])
    return lio, np.array(t), np.array(T), np.array(rows)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mission")
    ap.add_argument("--split", type=int, default=1)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--stop", type=int, default=None)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--save", default=None)
    a = ap.parse_args()
    mission = GrandTourMission(a.mission)
    cfg = make_config(mission, a.set)
    w = time.perf_counter()
    lio, t, T, rows = run(mission, cfg, a.split, a.start, a.stop)
    wall = time.perf_counter() - w
    tq, prism = mission.prism()
    e = prism_error(t, T, tq, prism)
    ms = rows[:, 1]
    print(json.dumps({
        "scans": len(rows), "wall_s": round(wall, 1), "ate_rmse_m": round(e["ate_rmse"], 4), "ate_p95_m": round(e["ate_p95"], 4),
        "ate_max_m": round(e["ate_max"], 4), "path_m": round(e["path_m"], 1),
        **{k: round(v, 4) for k, v in e.items() if k.startswith("rte")},
        "lever": np.round(e["lever"], 3).tolist(), "time_offset_ms": round(1e3 * e["time_offset"], 1),
        "ms_p50": round(float(np.percentile(ms, 50)), 2), "ms_p95": round(float(np.percentile(ms, 95)), 2),
        "ms_p99": round(float(np.percentile(ms, 99)), 2), "ms_max": round(float(ms.max()), 2),
        "stage_ms_mean": np.round(rows[:, 2:6].mean(0), 2).tolist(), "matched_mean": round(float(rows[:, 6].mean()), 0),
        "match_ratio": round(float((rows[:, 6] / np.maximum(1, rows[:, 7])).mean()), 3), "iterations": round(float(rows[:, 8].mean()), 2),
        "residual_mm": round(1e3 * float(np.median(rows[:, 9])), 1), "normalized": round(float(np.median(rows[:, 10])), 2),
        "clipped_imu": int(rows[:, 14].sum()), "cells": int(rows[-1, 15]), "map_MB": round(rows[-1, 16] / 1e6, 1),
        "gyro_bias": np.round(rows[-1, 17:20], 4).tolist(), "accel_bias": np.round(rows[-1, 20:23], 3).tolist(),
        "gravity": np.round(rows[-1, 23:26], 3).tolist()}, ensure_ascii=False))
    if a.save:
        np.savez_compressed(a.save, t=t, T=T, rows=rows, prism_t=e["_t"], prism_est=e["_est"], prism_gt=e["_gt"])


if __name__ == "__main__":
    main()
