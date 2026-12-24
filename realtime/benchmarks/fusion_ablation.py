"""Ablation of the colour fusion on real legged-robot data.

The odometry runs once; every fusion variant then sees exactly the same poses, points and images, so
differences come from the fusion alone. Scores use camera frames that no variant ever fuses, against
the final map:
  psnr   colour error per voxel, sRGB, after a per-frame gain; clipped pixels carry no colour and are skipped
  mae    median absolute error of the same samples, insensitive to moving specular highlights
  reproj median displacement [px] between the rendered map and the real image, by sparse optical flow
Each score is reported for all held-out frames and for the slower half of them (suffix _slow): a fast
held-out frame is itself blurred and misplaced, so it is a poor reference for a sharp map.
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np

from realtime import _core
from realtime.benchmarks.fusion_grandtour import psnr, to_srgb
from realtime.benchmarks.lio_grandtour import make_config
from realtime.sensors.camera_utils import camera_motion, core_camera, scaled
from realtime.sensors.grandtour import GrandTourMission


@dataclass
class Prepared:
    cam: object
    scans: list  # (t_end, world points)
    stamps: np.ndarray
    images: list
    lio: _core.Lio
    speed: np.ndarray  # predicted image speed [px/s] at 3 m, for frame selection


def prepare(mission: GrandTourMission, camera: str, start: int, stop: int, scale: float, overrides=()) -> Prepared:
    import cv2

    cfg = make_config(mission, list(overrides))
    cfg.history_seconds = 1e4
    lio = _core.Lio(cfg)
    imu, k, scans = mission.imu(), 0, []
    for scan in mission.scans(start, stop):
        j = np.searchsorted(imu[:, 0], scan.t_end + 0.006)
        lio.add_imu_batch(imu[k:j])
        k = j
        r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        if r.just_levelled:
            scans.clear()
        T = r.T_world_imu
        if r.levelled:
            scans.append((r.t, (lio.last_points_imu() @ T[:3, :3].T + T[:3, 3]).astype(np.float32)))
    cam0 = mission.camera(camera)
    cam = scaled(cam0, scale)
    st = mission.image_stamps(camera)
    idx = np.nonzero((st > scans[0][0] + 0.2) & (st < scans[-1][0] - 0.2))[0]

    def load(i):
        im = mission.image(camera, int(i), cam0).image
        return im if scale == 1 else cv2.resize(im, (cam.width, cam.height), interpolation=cv2.INTER_AREA)

    with ThreadPoolExecutor(4) as ex:
        images = list(ex.map(load, idx))
    f = cam.K[0, 0]
    speed = []
    for t in st[idx]:
        _, w, v, _ = camera_motion(lio, cam, float(t))
        speed.append(f * np.hypot(np.hypot(w[0], w[1]), np.hypot(v[0], v[1]) / 3.0))
    return Prepared(cam, scans, st[idx], images, lio, np.array(speed))


def select(p: Prepared, mode: str, period: float, holdout: int) -> np.ndarray:
    """Indices of the frames to fuse: 'all', 'uniform' (first frame of each window) or 'motion'
    (the frame with the lowest predicted image speed in each window). Held-out frames are excluded."""
    n = len(p.stamps)
    pool = np.arange(n)[np.arange(n) % holdout != 0]
    if mode == "all":
        return pool
    win = np.floor((p.stamps[pool] - p.stamps[0]) / period).astype(int)
    out = []
    for w in np.unique(win):
        c = pool[win == w]
        out.append(c[0] if mode == "uniform" else c[np.argmin(p.speed[c])])
    return np.array(out)


def build(p: Prepared, cfg: _core.ColorMapConfig, frames: np.ndarray, dt: float = 0.0, readout: float = 0.0, exposure: float = 0.0,
          cam=None) -> tuple[_core.ColorMap, list]:
    cam = cam or p.cam
    cc, m, k, stats = core_camera(cam), _core.ColorMap(cfg), 0, []
    for n, (t, xyz) in enumerate(p.scans):
        m.insert(xyz, 0, n + 1)
        while k < len(frames) and p.stamps[frames[k]] + dt <= t:
            i = frames[k]
            T, w, v, _ = camera_motion(p.lio, cam, float(p.stamps[i]) + dt)
            stats.append(m.integrate(p.images[i], cc, T, w, v, exposure, readout))
            k += 1
    return m, stats


def score(p: Prepared, m: _core.ColorMap, holdout: int, dt: float = 0.0, readout: float = 0.0, cam=None, flow: bool = True) -> dict:
    import cv2

    from realtime.visualization.render import linear_to_srgb8, splat

    cam = cam or p.cam
    cc = core_camera(cam)
    rows = []
    for i in range(0, len(p.stamps), holdout):
        T, w, v, _ = camera_motion(p.lio, cam, float(p.stamps[i]) + dt)
        _, s = m.evaluate(p.images[i], cc, T, w, v, 0.0, readout)
        s = s[s[:, 10] >= 2]
        u = s[(s[:, 6:9] < 0.93).all(1)]
        if len(u) < 300:
            continue
        e = to_srgb(u[:, 3:6]) - to_srgb(u[:, 6:9])
        row = [p.speed[i], float((e ** 2).mean(1).sum()), len(u), np.zeros(0), np.abs(e).mean(1)]
        rows.append(row)
        if not flow:
            continue
        im, z = splat(s[:, :2], s[:, 2], linear_to_srgb8(s[:, 3:6])[:, ::-1], m.config.voxel * cam.K[0, 0] / s[:, 2] * 1.3,
                      (cam.height, cam.width), background=(0, 0, 0))
        mask = cv2.erode((np.isfinite(z)).astype(np.uint8), np.ones((15, 15), np.uint8))
        a, b = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), cv2.cvtColor(p.images[i], cv2.COLOR_BGR2GRAY)
        b = np.where(np.isfinite(z), cv2.GaussianBlur(b, (0, 0), 1.5), 0).astype(np.uint8)
        a = cv2.GaussianBlur(a, (0, 0), 1.5)
        q = cv2.goodFeaturesToTrack(a, 300, 0.02, 10, mask=mask)
        if q is None:
            continue
        lk = dict(winSize=(31, 31), maxLevel=1)
        r, ok, _ = cv2.calcOpticalFlowPyrLK(a, b, q, None, **lk)
        back, ok2, _ = cv2.calcOpticalFlowPyrLK(b, a, r, None, **lk)
        good = (ok.ravel() == 1) & (ok2.ravel() == 1) & (np.linalg.norm((back - q).reshape(-1, 2), axis=1) < 0.5)
        d = np.linalg.norm((r - q).reshape(-1, 2), axis=1)[good]
        row[3] = d[d < 25]
    out = {}
    slow = np.median([r[0] for r in rows])
    for tag, sel in (("", rows), ("_slow", [r for r in rows if r[0] <= slow])):
        out["psnr" + tag] = round(psnr(sum(r[1] for r in sel) / max(1, sum(r[2] for r in sel))), 2)
        out["mae" + tag] = round(float(np.median(np.concatenate([r[4] for r in sel]))), 4)
        d = np.concatenate([r[3] for r in sel])
        if len(d):
            out["reproj_p50" + tag] = round(float(np.median(d)), 3)
            out["reproj_p90" + tag] = round(float(np.percentile(d, 90)), 3)
            out["tracked" + tag] = len(d)
    return out


# Each variant adds one mechanism to the previous one, so the table reads as a cumulative ablation.
VARIANTS = {
    "average": dict(exposure_compensation=False, vignetting=False, motion_weighting=False),
    "+exposure": dict(exposure_compensation=True, vignetting=False, motion_weighting=False),
    "+shading": dict(exposure_compensation=True, vignetting=True, motion_weighting=False),
    "+weighting": dict(exposure_compensation=True, vignetting=True, motion_weighting=True),
    "uniform": dict(exposure_compensation=True, vignetting=True, motion_weighting=True, select="uniform"),
    "motion": dict(exposure_compensation=True, vignetting=True, motion_weighting=True, select="motion"),
}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mission")
    ap.add_argument("--camera", default="hdr_front")
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--stop", type=int, default=400)
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--voxel", type=float, default=0.03)
    ap.add_argument("--holdout", type=int, default=8)
    ap.add_argument("--period", type=float, default=0.5, help="keyframe period of the selection variants [s]")
    ap.add_argument("--variants", nargs="*", default=list(VARIANTS))
    a = ap.parse_args()
    mission = GrandTourMission(a.mission)
    p = prepare(mission, a.camera, a.start, a.stop, a.scale)
    print(json.dumps({"mission": mission.root.name, "camera": a.camera, "scans": len(p.scans), "frames": len(p.images),
                      "image_speed_px_s_p10_50_90": np.percentile(p.speed, [10, 50, 90]).round(1).tolist()}), flush=True)
    for name in a.variants:
        v = dict(VARIANTS[name])
        f = select(p, v.pop("select", "all"), a.period, a.holdout)
        cfg = _core.ColorMapConfig()
        cfg.voxel = a.voxel
        for k, x in v.items():
            setattr(cfg, k, x)
        m, st = build(p, cfg, f)
        gain, shade, _ = m.photometry()
        m.config.exposure_compensation = True  # every variant is compared after a free per-frame gain
        r = score(p, m, a.holdout)
        views = m.extract(min_hits=2)["views"]
        print(json.dumps({"variant": name, "fused": len(f), **r, "colored": round(float((views >= 1).mean()), 3),
                          "final_gain": round(float(gain[1]), 3), "corner_shading": round(float(np.exp(np.sum(shade))), 3),
                          "ms": round(float(np.median([s.ms_total for s in st])), 2),
                          "speed_px_s": round(float(np.median(p.speed[f])), 1)}), flush=True)


if __name__ == "__main__":
    main()
