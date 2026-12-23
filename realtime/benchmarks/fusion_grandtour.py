"""Causal LiDAR + RGB fusion on a GrandTour mission, scored on camera frames that are never fused.

    python -m realtime.benchmarks.fusion_grandtour MISSION --camera hdr_front --stop 600
"""
from __future__ import annotations

import argparse
import json
import time

import numpy as np

from realtime import _core
from realtime.benchmarks.lio_grandtour import make_config
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.sensors.grandtour import GrandTourMission


def psnr(e2: float) -> float:
    return float(-10 * np.log10(max(e2, 1e-12)))


def to_srgb(x: np.ndarray) -> np.ndarray:
    x = np.clip(x, 0, 1)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


class FusionRun:
    def __init__(self, mission: GrandTourMission, camera: str, cfg: _core.ColorMapConfig, overrides=(), holdout: int = 10,
                 time_offset: float = 0.0, readout: float = 0.0, exposure: float = 0.0):
        self.mission = mission
        self.cam = mission.camera(camera)
        self.core_cam = core_camera(self.cam)
        self.lio = _core.Lio(make_config(mission, list(overrides)))
        self.map = _core.ColorMap(cfg)
        self.stamps = mission.image_stamps(camera)
        self.holdout, self.dt, self.readout, self.exposure = holdout, time_offset, readout, exposure
        self.imu = mission.imu()
        self.k_imu = 0
        self.k_img = 0
        self.scan = 0
        self.lio_ms, self.insert_ms, self.fuse, self.held = [], [], [], []
        self.samples = []

    def step(self, scan) -> bool:
        j = np.searchsorted(self.imu[:, 0], scan.t_end + 0.006)
        self.lio.add_imu_batch(self.imu[self.k_imu:j])
        self.k_imu = j
        r = self.lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        if not r.levelled:
            self.k_img = int(np.searchsorted(self.stamps + self.dt, r.t))
            return False
        self.lio_ms.append(r.ms_total)
        self.scan += 1
        t = time.perf_counter()
        T = r.T_world_imu
        p = self.lio.last_points_imu()
        self.map.insert((p @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)), 0, self.scan)
        self.insert_ms.append(1e3 * (time.perf_counter() - t))
        while self.k_img < len(self.stamps) and self.stamps[self.k_img] + self.dt + 0.5 * self.readout <= r.t:
            self.frame(self.k_img)
            self.k_img += 1
        return True

    def frame(self, k: int) -> None:
        m = camera_motion(self.lio, self.cam, float(self.stamps[k]) + self.dt)
        if m is None:
            return
        T, w, v, _ = m
        im = self.mission.image(self.cam.name, k, self.cam).image
        args = dict(image=im, camera=self.core_cam, T_map_cam=T, omega=w, velocity=v, exposure=self.exposure, readout=self.readout)
        if self.holdout and k % self.holdout == 0:
            st, s = self.map.evaluate(**args)
            s = s[s[:, 10] >= 2]
            if len(s) > 200:
                e = to_srgb(s[:, 3:6]) - to_srgb(s[:, 6:9])
                self.held.append([k, len(s), float((e ** 2).mean()), float(np.median(np.abs(e))), st.visible, np.linalg.norm(w),
                                  np.corrcoef(s[:, 3:6].mean(1), s[:, 6:9].mean(1))[0, 1]])
            return
        st = self.map.integrate(**args)
        self.fuse.append([k, st.ms_total, st.ms_cull, st.ms_depth, st.ms_color, st.candidates, st.visible, st.updated, *st.gain,
                          st.sigma_px_median, st.residual_median])

    def summary(self) -> dict:
        f, h = np.array(self.fuse), np.array(self.held)
        d = self.map.extract(min_hits=2)
        v = d["views"]
        return {
            "scans": self.scan, "frames": len(f), "heldout_frames": len(h),
            "heldout_psnr_db": round(psnr(float(np.average(h[:, 2], weights=h[:, 1]))), 3),
            "heldout_mae": round(float(np.average(h[:, 3], weights=h[:, 1])), 4),
            "heldout_corr": round(float(np.average(h[:, 6], weights=h[:, 1])), 4),
            "voxels": len(self.map), "voxels_2hits": int(len(v)), "colored_1view": round(float((v >= 1).mean()), 4),
            "colored_3views": round(float((v >= 3).mean()), 4), "deviation_median": round(float(np.median(d["deviation"][v >= 3])), 4),
            "map_MB": round(self.map.bytes / 1e6, 1), "lio_ms_p50": round(float(np.median(self.lio_ms)), 2),
            "insert_ms_p50": round(float(np.median(self.insert_ms)), 2),
            "fuse_ms_p50": round(float(np.median(f[:, 1])), 2), "fuse_ms_p95": round(float(np.percentile(f[:, 1], 95)), 2),
            "fuse_stage_ms": np.round(np.median(f[:, 2:5], axis=0), 2).tolist(), "visible_median": int(np.median(f[:, 6])),
            "sigma_px_median": round(float(np.median(f[:, 11])), 2)}


def color_config(items) -> _core.ColorMapConfig:
    c = _core.ColorMapConfig()
    for item in items:
        k, v = item.split("=", 1)
        cur = getattr(c, k)
        setattr(c, k, v.lower() == "true" if isinstance(cur, bool) else type(cur)(json.loads(v)))
    return c


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mission")
    ap.add_argument("--camera", default="hdr_front")
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--stop", type=int, default=600)
    ap.add_argument("--set", action="append", default=[], help="ColorMapConfig field")
    ap.add_argument("--time-offset", type=float, default=0.0)
    ap.add_argument("--readout", type=float, default=0.0)
    ap.add_argument("--exposure", type=float, default=0.0)
    ap.add_argument("--save", default=None)
    a = ap.parse_args()
    m = GrandTourMission(a.mission)
    run = FusionRun(m, a.camera, color_config(a.set), time_offset=a.time_offset, readout=a.readout, exposure=a.exposure)
    for scan in m.scans(a.start, a.stop):
        run.step(scan)
    print(json.dumps(run.summary(), ensure_ascii=False))
    if a.save:
        np.savez_compressed(a.save, **run.map.extract(min_hits=1), fuse=np.array(run.fuse), held=np.array(run.held))


if __name__ == "__main__":
    main()
