"""Convergence, repeatability and effect of the camera calibration on real data (GrandTour, ANYmal, MID-360).

    python -I -m realtime.benchmarks.calibration_grandtour basin MISSION --camera hdr_front --out basin.jsonl --cache DIR

Reference is the calibration shipped with the dataset, which has errors of its own. "error" below means
the difference to that reference, in the camera frame: degrees, centimetres, milliseconds.
Every finished run is appended to --out; a run that is already there is skipped, so the script can be
stopped and restarted.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.benchmarks.fusion_ablation import Prepared, build, score
from realtime.benchmarks.lio_grandtour import make_config
from realtime.calibration.coarse import GyroIntegral, coarse_calibration, visual_rotations
from realtime.calibration.online import CameraTracker, OnlineCalibrator, OnlineConfig, refine
from realtime.calibration.pairs import PairCalibrator, thin
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration
from realtime.geometry import inv, make
from realtime.sensors.camera_utils import camera_motion, core_camera, scaled
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.types import CameraModel

DIAGONAL = np.array([1.0, -1.0, 1.0]) / np.sqrt(3)  # injected errors act on all three axes at once


def injection(deg: float = 0.0, cm: float = 0.0, ms: float = 0.0) -> np.ndarray:
    return np.r_[np.radians(deg) * DIAGONAL, 0.01 * cm * DIAGONAL[[0, 2, 1]], 1e-3 * ms, 0.0]


@dataclass
class Data:
    mission: GrandTourMission
    lio: _core.Lio
    scans: list           # (t_end, world points)
    t: np.ndarray
    base: float           # first IMU stamp; all times on the command line are relative to it

    def cloud(self, t: float, span: float = 1.0) -> np.ndarray:
        j = np.nonzero(np.abs(self.t - t) < span)[0]
        return thin(np.concatenate([self.scans[k][1] for k in j]), 0.03)


@dataclass
class Images:
    cam: CameraModel
    stamps: np.ndarray
    data: np.ndarray

    def between(self, a: float, b: float) -> np.ndarray:
        return np.nonzero((self.stamps > a) & (self.stamps < b))[0]


def load(mission: GrandTourMission, seconds: float) -> Data:
    cfg = make_config(mission, [])
    cfg.history_seconds = 1e4
    lio, imu, k, scans = _core.Lio(cfg), mission.imu(), 0, []
    for scan in mission.scans(0, int(seconds * 10) + 25):
        j = np.searchsorted(imu[:, 0], scan.t_end + 0.006)
        lio.add_imu_batch(imu[k:j])
        k = j
        r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        if r.just_levelled:
            scans.clear()
        T = r.T_world_imu
        if r.levelled:
            scans.append((r.t, (lio.last_points_imu() @ T[:3, :3].T + T[:3, 3]).astype(np.float32)))
    return Data(mission, lio, scans, np.array([s[0] for s in scans]), float(imu[0, 0]))


def load_images(mission: GrandTourMission, name: str, scale: float, count: int, cache: Path) -> Images:
    import cv2

    full = mission.camera(name)
    cam, stamps = scaled(full, scale), mission.image_stamps(name)
    n, path = min(count, len(stamps)), cache / f"{name}_{scale}.npy"
    if not path.exists():
        cache.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        out = np.lib.format.open_memmap(tmp, mode="w+", dtype=np.uint8, shape=(n, cam.height, cam.width, 3))

        def one(i: int) -> None:
            out[i] = cv2.resize(mission.image(name, i, full).image, (cam.width, cam.height), interpolation=cv2.INTER_AREA)

        with ThreadPoolExecutor(2) as ex:
            list(ex.map(one, range(n)))
        out.flush()
        tmp.rename(path)
    data = np.load(path, mmap_mode="r")
    return Images(cam, stamps[:len(data)], data)


def show(d: np.ndarray) -> list[float]:
    return np.round(d * DISPLAY_UNITS, 3).tolist()


def keyframes(data: Data, im: Images, start: float, stop: float, period: float) -> PairCalibrator:
    pc, last = PairCalibrator(im.cam, data.lio), -np.inf
    for i in im.between(data.base + start, data.base + stop):
        if im.stamps[i] - last >= period:
            last = im.stamps[i]
            pc.add(np.asarray(im.data[i]), last, data.cloud(last))
    return pc


def batch(data: Data, im: Images, start: float, stop: float, d0: np.ndarray, period: float) -> dict:
    ref = CameraCalibration.of(im.cam)
    pc = keyframes(data, im, start, stop, period)
    t = time.perf_counter()
    r = refine(pc, ref.plus(d0))
    path = [r.calibration.minus(x) for _, x in r.history]
    settled = next(k for k in range(len(path)) if all((np.abs(p[:3]) < np.radians(0.1)).all() and abs(p[6]) < 1e-3 for p in path[k:]))
    return {"window": [start, stop], "injected": show(d0), "error": show(r.calibration.minus(ref)), "sigma": show(r.sigma),
            "unobservable": np.round(r.unobservable, 2).tolist(), "keyframes": len(pc.keyframes), "pairs": r.pairs,
            "iterations": r.iterations, "settled_after": settled + 1, "residual": round(r.residual, 4),
            "seconds": round(time.perf_counter() - t, 1), "load": round(os.getloadavg()[0], 1)}


BASIN = {
    "0": {}, **{f"rot{v}": dict(deg=v) for v in (0.25, 0.5, 1, 2, 3, 4, 6)}, **{f"trans{v}": dict(cm=v) for v in (1, 3, 5, 10)},
    **{f"time{v}": dict(ms=v) for v in (-50, -20, -5, 5, 20, 50, 100)},
    "mix_small": dict(deg=0.5, cm=1, ms=5), "mix_medium": dict(deg=1, cm=3, ms=20), "mix_medium_neg": dict(deg=-1, cm=-3, ms=-20),
    "mix_large": dict(deg=2, cm=5, ms=50), "mix_large_neg": dict(deg=-2, cm=-5, ms=-50),
}


class MovedCamera:
    """Odometry in which the IMU frame jumps by a fixed transform at time t. For the calibration this is the same
    as a camera that is knocked out of place, or whose clock steps: the calibration changes from X to X.plus(d)."""

    def __init__(self, lio: _core.Lio, ref: CameraCalibration, t: float, d: np.ndarray):
        self.lio, self.t, self.step = lio, t, float(d[6])
        self.E = ref.T_imu_cam @ inv(ref.plus(d).T_imu_cam)

    def state_at(self, t: float):
        s = self.lio.state_at(t if t < self.t else t - self.step)
        if s is None or t < self.t:
            return s
        T, v, w, age = s
        return T @ self.E, v + T[:3, :3] @ np.cross(w, self.E[:3, 3]), self.E[:3, :3].T @ w, age


def stream(data: Data, im: Images, start: float, stop: float, d0: np.ndarray, knock_at: float | None, knock: np.ndarray) -> dict:
    """The streaming estimator, optionally with a camera that moves by `knock` at time knock_at."""
    ref = CameraCalibration.of(im.cam)
    source = data.lio if knock_at is None else MovedCamera(data.lio, ref, data.base + knock_at, knock)
    tr = CameraTracker(PairCalibrator(im.cam, source), ref.plus(d0))
    ms, rows = [], []
    for i in im.between(data.base + start, data.base + stop):
        t = float(im.stamps[i])
        if not tr.wants(t):
            continue
        truth = ref if knock_at is None or t < data.base + knock_at else ref.plus(knock)
        cloud, image = data.cloud(t), np.asarray(im.data[i])
        w = time.perf_counter()
        s = tr.offer(image, t, cloud)
        ms.append(1e3 * (time.perf_counter() - w))
        rows.append({"t": round(t - data.base - start, 2), "level": tr.level, "health": s.health.value,
                     "error": show(s.calibration.minus(truth)), "sigma": show(s.sigma)})
    e = np.array([r["error"] for r in rows])
    rot = np.linalg.norm(e[:, :3], axis=1)

    def since(ok: np.ndarray) -> float | None:
        bad = np.nonzero(~ok)[0]
        k = 0 if len(bad) == 0 else bad[-1] + 1
        return rows[k]["t"] if k < len(rows) else None

    first = next((r["t"] for r in rows if r["health"] == "converged"), None)
    return {"window": [start, stop], "injected": show(d0), "knock": None if knock_at is None else [knock_at - start, show(knock)],
            "changes": [round(t - data.base - start, 1) for t in tr.changes],
            "rot_below_0.3deg_s": since(rot < 0.3), "rot_below_0.15deg_s": since(rot < 0.15),
            "time_below_3ms_s": since(np.abs(e[:, 6]) < 3), "first_converged_s": first, "final": rows[-1], "rejected": tr.filter.rejected,
            "ms_p50_p95_p99_max": np.round(np.r_[np.percentile(ms, [50, 95, 99]), max(ms)], 1).tolist(), "calls": len(ms),
            "load": round(os.getloadavg()[0], 1), "history": rows}


def map_sums(data: Data, im: Images, start: float, stop: float, d0: np.ndarray, reference: Images | None, voxel: float = 0.03) -> dict:
    """ColorMap.calibration_sums(): against the map the camera paints itself, or against a map that another
    camera painted with the dataset calibration. One linear solve, no iteration: "response" is the fraction
    of the injected error that the solve recovers (1 = all)."""
    ref = CameraCalibration.of(im.cam)

    def solve(d: np.ndarray) -> np.ndarray:
        cfg = _core.ColorMapConfig()
        cfg.voxel, cfg.calibration_samples = voxel, 3000
        m, cam = _core.ColorMap(cfg), ref.plus(d).apply(im.cam)
        filt = OnlineCalibrator(ref.plus(d), OnlineConfig(memory=1e9, min_count=50, gate=1e9, max_step=1e9))
        ids, k, q = im.between(data.base + start, data.base + stop), 0, 0
        ref_ids = [] if reference is None else reference.between(data.base + start, data.base + stop)
        for n, (t, xyz) in enumerate(data.scans):
            if not data.base + start < t < data.base + stop:
                continue
            m.insert(xyz, 0, n + 1)
            while q < len(ref_ids) and reference.stamps[ref_ids[q]] <= t:
                T, w, v, _ = camera_motion(data.lio, reference.cam, float(reference.stamps[ref_ids[q]]))
                m.integrate(np.asarray(reference.data[ref_ids[q]]), core_camera(reference.cam), T, w, v, camera_id=1)
                q += 1
            while k < len(ids) and im.stamps[ids[k]] + d[6] <= t:
                T, w, v, _ = camera_motion(data.lio, cam, float(im.stamps[ids[k]]) + d[6])
                m.calibration_sums(True)
                run = m.integrate if reference is None else m.evaluate
                run(np.asarray(im.data[ids[k]]), core_camera(cam), T, w, v)
                H, b, cost, count = m.calibration_sums(True)
                if t > data.base + start + 2:
                    filt.add(H, b, cost, count)
                k += 1
        filt.update()
        return filt.x.minus(ref) - d

    zero, got = solve(np.zeros(8)), solve(d0)
    on = np.abs(d0) > 0
    return {"window": [start, stop], "injected": show(d0), "step_without_error": show(zero), "step": show(got),
            "response": np.round(-(got - zero)[on] / d0[on], 2).tolist()}


def from_scratch(data: Data, im: Images, start: float, stop: float, period: float) -> dict:
    """Coarse calibration without any knowledge of rotation or time, then the photometric refinement. Only
    the translation starts from a value that is 3 cm wrong, as a drawing would provide."""
    ref, imu = CameraCalibration.of(im.cam), data.mission.imu()
    v = visual_rotations(im.cam, im.stamps, lambda i: np.asarray(im.data[i]), im.between(data.base + start, data.base + stop))
    c = coarse_calibration(v, GyroIntegral(imu[:, 0], imu[:, 1:4]))
    x0 = CameraCalibration(make(c.R_imu_cam, ref.plus(injection(cm=3)).T_imu_cam[:3, 3]), c.time_offset)
    pc = keyframes(data, im, start, stop, period)
    r = refine(pc, x0)
    return {"window": [start, stop], "coarse_error": show(x0.minus(ref)),
            "coarse_sigma_deg_ms": [round(float(np.degrees(c.sigma_rotation)), 2),
            round(1e3 * c.sigma_time, 2)], "correlation": round(c.correlation, 4), "axis_ratio": round(c.axis_ratio, 3), "coarse_ok": c.ok,
            "image_pairs": [c.inliers, c.samples], "error": show(r.calibration.minus(ref)),
            "sigma": show(r.sigma), "iterations": r.iterations}


def fusion_cost(data: Data, im: Images, start: float, stop: float, voxel: float = 0.03) -> dict:
    """Extra time per image for the normal equations inside ColorMap."""
    out = {}
    for samples in (0, 3000):
        cfg = _core.ColorMapConfig()
        cfg.voxel, cfg.calibration_samples = voxel, samples
        m, ms, k, ids = _core.ColorMap(cfg), [], 0, im.between(data.base + start, data.base + stop)
        for n, (t, xyz) in enumerate(data.scans):
            if not data.base + start < t < data.base + stop:
                continue
            m.insert(xyz, 0, n + 1)
            while k < len(ids) and im.stamps[ids[k]] <= t:
                T, w, v, _ = camera_motion(data.lio, im.cam, float(im.stamps[ids[k]]))
                ms.append(m.integrate(np.array(im.data[ids[k]]), core_camera(im.cam), T, w, v).ms_total)
                k += 1
        ms = np.array(ms[20:])
        out[f"samples_{samples}_ms_p50_p95_p99_max"] = np.round(np.r_[np.percentile(ms, [50, 95, 99]), ms.max()], 2).tolist()
    return {"window": [start, stop], **out, "frames": len(ms), "load": round(os.getloadavg()[0], 1)}


def fusion(data: Data, im: Images, start: float, stop: float, calib: CameraCalibration, voxel: float = 0.03) -> dict:
    """Quality of the coloured map on frames that were not fused."""
    cam = calib.apply(im.cam)
    ids = im.between(data.base + start + 0.3, data.base + stop - 0.3)
    scans = [s for s in data.scans if data.base + start < s[0] < data.base + stop]
    speed = []
    for i in ids:
        _, w, v, _ = camera_motion(data.lio, im.cam, float(im.stamps[i]))
        speed.append(im.cam.K[0, 0] * np.hypot(np.hypot(w[0], w[1]), np.hypot(v[0], v[1]) / 3.0))
    p = Prepared(im.cam, scans, im.stamps[ids], [np.asarray(im.data[i]) for i in ids], data.lio, np.array(speed))
    frames = np.arange(len(ids))[np.arange(len(ids)) % 8 != 0]
    cfg = _core.ColorMapConfig()
    cfg.voxel = voxel
    m, _ = build(p, cfg, frames, calib.time_offset, cam=cam)
    views = m.extract(min_hits=2)["views"]
    return {"window": [start, stop], "calibration": show(calib.minus(CameraCalibration.of(im.cam))), "fused": len(frames),
            **score(p, m, 8, calib.time_offset, cam=cam), "colored_1": round(float((views >= 1).mean()), 4),
            "colored_3": round(float((views >= 3).mean()), 4)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("experiment", choices=["basin", "repeat", "scratch", "stream", "map", "fusion", "cost"])
    ap.add_argument("mission")
    ap.add_argument("--camera", default="hdr_front")
    ap.add_argument("--other", default="alphasense_front_center", help="camera that paints the reference map (map)")
    ap.add_argument("--start", type=float, default=40.0)
    ap.add_argument("--length", type=float, default=20.0)
    ap.add_argument("--period", type=float, default=0.5, help="keyframe period of the batch runs [s]")
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--estimate", type=float, nargs=7, default=None, help="extra calibration for fusion: deg deg deg cm cm cm ms")
    ap.add_argument("--cache", type=Path, required=True, help="directory for resized images, outside the repository")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    end = 145.0 if a.experiment in ("repeat", "scratch") else a.start + a.length + 2
    mission = GrandTourMission(a.mission)
    data, im = load(mission, end), load_images(mission, a.camera, a.scale, 1500, a.cache)
    done = {json.loads(s)["key"] for s in a.out.read_text().splitlines()} if a.out.exists() else set()

    def record(key: str, run, *args) -> None:
        key = f"{a.experiment}/{a.camera}/{key}"
        if key in done:
            return
        r = {"key": key, **run(*args)}
        with a.out.open("a") as f:
            f.write(json.dumps(r) + "\n")
        print(json.dumps({k: v for k, v in r.items() if k != "history"}), flush=True)

    s0, s1 = a.start, a.start + a.length
    if a.experiment == "basin":
        for name, spec in BASIN.items():
            record(f"{s0:g}/{name}", batch, data, im, s0, s1, injection(**spec), a.period)
    elif a.experiment == "repeat":
        for start in np.arange(20.0, 125.0, a.length):
            for name in ("0", "mix_medium"):
                record(f"{start:g}/{name}", batch, data, im, start, start + a.length, injection(**BASIN[name]), a.period)
    elif a.experiment == "scratch":
        for start in np.arange(20.0, 110.0, 30.0):
            record(f"{start:g}", from_scratch, data, im, start, start + 30.0, a.period)
    elif a.experiment == "cost":
        record(f"{s0:g}", fusion_cost, data, im, s0, s1)
    elif a.experiment == "stream":
        none = np.zeros(8)
        for name in ("0", "mix_medium", "mix_medium_neg", "mix_large"):
            record(f"{s0:g}/{name}", stream, data, im, s0, s1, injection(**BASIN[name]), None, none)
        record(f"{s0:g}/knock", stream, data, im, s0, s1, none, s0 + 0.5 * a.length, injection(deg=1.0))
    elif a.experiment == "map":
        other = load_images(mission, a.other, a.scale, 1500, a.cache)
        for name in ("rot0.5", "trans3", "time20"):
            record(f"self/{name}", map_sums, data, im, s0, s1, injection(**BASIN[name]), None)
            record(f"reference/{name}", map_sums, data, im, s0, s1, injection(**BASIN[name]), other)
    else:
        ref = CameraCalibration.of(im.cam)
        for name in ("0", "rot0.25", "rot0.5", "rot1", "rot2", "trans1", "trans3", "trans5", "time5", "time20", "time50", "mix_medium"):
            record(f"{s0:g}/{name}", fusion, data, im, s0, s1, ref.plus(injection(**BASIN[name])))
        if a.estimate:
            record(f"{s0:g}/estimate", fusion, data, im, s0, s1, ref.plus(np.r_[a.estimate, 0.0] / DISPLAY_UNITS))


if __name__ == "__main__":
    main()
