"""Camera calibration from 20 s of the public recording, started from an extrinsic rotation that is DEG wrong.   calibrate.py OUT DEG START LENGTH"""
import json, sys, time
from pathlib import Path
import numpy as np
from realtime.benchmarks import calibration_grandtour as C
from realtime.calibration.online import refine
from realtime.calibration.state import CameraCalibration
from realtime.geometry import rot
from realtime.sensors.grandtour import GrandTourMission
out, deg, start, length = sys.argv[1], *map(float, sys.argv[2:5])
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
data = C.load(m, start + length)
im = C.load_images(m, "hdr_front", 0.5, int((start + length + 1) * 10), Path(out).parent / "cache")
ref = CameraCalibration.of(im.cam)
E = np.eye(4); E[:3, :3] = rot("y", np.radians(deg))
wrong = CameraCalibration(ref.T_imu_cam @ E, ref.time_offset, ref.readout)
pc = C.keyframes(data, im, start, start + length, 0.5)
t = time.perf_counter(); r = refine(pc, wrong)
print(json.dumps({"start_error": C.show(wrong.minus(ref)), "error": C.show(r.calibration.minus(ref)), "sigma": C.show(r.sigma), "keyframes": len(pc.keyframes), "pairs": r.pairs, "iterations": r.iterations, "seconds": round(time.perf_counter() - t, 1)}))
np.savez(out, T=r.calibration.T_imu_cam, dt=r.calibration.time_offset, T_ref=ref.T_imu_cam)
