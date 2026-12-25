"""Same as show/calibrate.py, but reads the cached images and writes nothing."""
import json, sys, time, os
from pathlib import Path
import numpy as np
sys.path.insert(0,"/home/user/G1")
from realtime.benchmarks import calibration_grandtour as C
from realtime.calibration.online import refine
from realtime.calibration.state import CameraCalibration
from realtime.geometry import rot
from realtime.sensors.grandtour import GrandTourMission
deg, start, length = map(float, sys.argv[1:4])
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
data = C.load(m, start + length)
im = C.load_images(m, "hdr_front", 0.5, int((start + length + 1) * 10), Path("/tmp/claude-0/s/952302915169/scratchpad/show/cache"))
print("images in the cache", len(im.stamps), "first scan after s", round(data.t[0]-data.base,2))
ref = CameraCalibration.of(im.cam)
E = np.eye(4); E[:3, :3] = rot("y", np.radians(deg))
wrong = CameraCalibration(ref.T_imu_cam @ E, ref.time_offset, ref.readout)
pc = C.keyframes(data, im, start, start + length, 0.5)
t = time.perf_counter(); r = refine(pc, wrong)
print(json.dumps({"window":[start,start+length],"start_error": C.show(wrong.minus(ref)), "error": C.show(r.calibration.minus(ref)), "sigma": C.show(r.sigma), "keyframes": len(pc.keyframes), "pairs": r.pairs, "iterations": r.iterations, "seconds": round(time.perf_counter() - t, 1),"cpu":round(time.process_time(),1)}))
