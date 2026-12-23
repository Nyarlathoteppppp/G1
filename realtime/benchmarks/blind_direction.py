"""How far does the odometry drift when LiDAR cannot see one direction? Measured on a real walk.

    python -m realtime.benchmarks.blind_direction run.bag [--axis x] [--stop 90]

A corridor with blank walls is hard to find in public data, and a synthetic one has an ideal IMU. So LiDAR is
blinded on purpose: it keeps everything except the position along one world axis (LioConfig.blind_axis). The
same filter with full LiDAR is the reference; its own error over a few metres is about a centimetre. Reported:
the error that builds up along the axis within windows of a few seconds, and what the filter expected.

The bag must hold /livox/lidar, /livox/imu and /g1/joint_state (feet relative to the sensor), as in HR2-KILO.
"""
from __future__ import annotations

import argparse
import json

import numpy as np

from realtime import _core
from realtime.config import g1
from realtime.localization.leg_odometry import LegConfig, LegOdometry
from realtime.sensors.bag import BagReplay


class Filter:
    def __init__(self, axis: np.ndarray | None, legs: LegConfig | None, offset: float, accel_noise: float | None = None):
        cfg = g1.core_config().lio
        cfg.lidar_time_offset = offset
        if accel_noise is not None:
            cfg.accel_noise = accel_noise
        if axis is not None:
            cfg.blind_axis = axis
        self.lio, self.offset = _core.Lio(cfg), offset
        self.legs = LegOdometry(legs) if legs is not None else None
        self.gyro, self.bias, self.up = np.zeros(3), np.zeros(3), np.array([0.0, 0.0, -1.0])
        self.t, self.p, self.v, self.sigma, self.sigma_v, self.path = [], [], [], [], [], 0.0

    def imu(self, row):
        self.lio.add_imu_batch(row[None])
        self.gyro = row[1:4]

    def feet(self, t, r, v):
        if self.legs is not None:
            self.legs.push(t, r, v, self.gyro - self.bias, self.up)

    def scan(self, s, axis):
        if self.legs is not None and (leg := self.legs.velocity(s.t_end + self.offset)) is not None:
            self.lio.add_velocity(*leg)
        r = self.lio.process(s.t0, s.t_end, s.xyz, s.rel_time)
        T, P = np.asarray(r.T_world_imu), np.asarray(self.lio.covariance)
        if r.just_levelled:
            self.t.clear(), self.p.clear(), self.v.clear(), self.sigma.clear(), self.sigma_v.clear()
        if r.ok:
            self.up, self.bias = T[2, :3], np.asarray(r.gyro_bias)
            self.t.append(r.t), self.p.append(T[:3, 3].copy()), self.v.append(np.asarray(r.velocity)), self.sigma.append(axis @ P[3:6, 3:6] @ axis), self.sigma_v.append(axis @ P[6:9, 6:9] @ axis)


def windows(ref: Filter, f: Filter, axis: np.ndarray, seconds: float) -> dict:
    t = np.array(ref.t)
    keep = np.isin(np.round(t, 4), np.round(f.t, 4))
    e = (np.array(f.p) - np.array(ref.p)[keep]) @ axis
    ev = (np.array(f.v) - np.array(ref.v)[keep]) @ axis
    s2 = np.array(f.sigma)
    n = max(1, int(round(seconds / float(np.median(np.diff(f.t))))))
    d = np.abs(e[n:] - e[:-n])
    grow = np.sqrt(np.maximum(1e-12, s2[n:] - s2[:-n]))
    return {"window_s": seconds, "drift_m_p50_p95_max": [round(float(x), 3) for x in (*np.percentile(d, (50, 95)), d.max())],
            "expected_sigma_m": round(float(np.median(grow)), 3), "share_within_2_sigma": round(float(np.mean(d < 2 * grow)), 3),
            "speed_error_rms": round(float(np.sqrt((ev ** 2).mean())), 3), "speed_sigma": round(float(np.sqrt(np.median(f.sigma_v))), 3), "end_error_m": round(float(e[-1]), 3)}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--axis", default="x", choices=("x", "y"))
    ap.add_argument("--offset", type=float, default=0.0087)
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--stop", type=float, default=90.0)
    ap.add_argument("--accel-noise", type=float, default=None)
    ap.add_argument("--leg-sigma", type=float, default=LegConfig().sigma)
    ap.add_argument("--leg-sigma-scale", type=float, default=LegConfig().sigma_scale)
    a = ap.parse_args()
    axis = np.eye(3)[0 if a.axis == "x" else 1]
    legs = LegConfig(sigma=a.leg_sigma, sigma_scale=a.leg_sigma_scale)
    ref = Filter(None, None, a.offset)
    others = {"imu": Filter(axis, None, a.offset, a.accel_noise), "imu + legs": Filter(axis, legs, a.offset, a.accel_noise)}
    everyone = [ref, *others.values()]
    upright = np.asarray(g1.core_config().lio.T_body_imu)[:3, :3]  # the feet are given in axes parallel to the body
    bag = BagReplay(a.bag, topics={"/livox/imu": "imu", "/livox/lidar": "scan", "/g1/joint_state": "joints"})
    pending, last, k = [], -np.inf, 0
    for e in bag.events(("imu", "scan", "joints"), a.start, a.stop):
        if e.kind == "imu":
            last = e.data[0]
            for f in everyone:
                f.imu(e.data)
        elif e.kind == "joints":
            k += 1
            if k % 4 == 0:
                r, v = e.data.position.reshape(2, 3) @ upright, e.data.velocity.reshape(2, 3) @ upright
                for f in everyone:
                    f.feet(e.data.t, r, v)
        else:
            pending.append(e.data)
        while pending and last >= pending[0].t_end + a.offset:
            s = pending.pop(0)
            for f in everyone:
                f.scan(s, axis)
    p = np.array(ref.p)
    path = float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
    for name, f in others.items():
        for w in (2.0, 5.0, 10.0):
            print(json.dumps({"bag": a.bag.rsplit("/", 1)[-1], "axis": a.axis, "filter": name, "path_m": round(path, 1), "seconds": round(ref.t[-1] - ref.t[0], 1), **windows(ref, f, axis, w)}), flush=True)


if __name__ == "__main__":
    main()
