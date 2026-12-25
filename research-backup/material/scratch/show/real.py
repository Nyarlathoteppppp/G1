"""Fuses LiDAR and RGB of a public recording exactly as in benchmarks/fusion_grandtour.py and keeps the map and the poses of the
frames that were not fused, for pictures.   real.py OUT CAMERA STOP VOXEL EVERY [DEG]
EVERY: only every n-th image is offered. DEG: the calibration of the camera is this wrong (rotation about its vertical axis)."""
import json, sys, time
import numpy as np
from realtime.benchmarks import fusion_grandtour as F
from realtime.geometry import rot
from realtime.sensors.camera_utils import camera_motion
from realtime.sensors.grandtour import GrandTourMission

out, camera, stop, voxel, every = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5])
given = sys.argv[6] if len(sys.argv) > 6 else "0"
deg = 0.0 if given.endswith(".npz") else float(given)
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
c = np.load(given) if given.endswith(".npz") else None
run = F.FusionRun(m, camera, F.color_config([f"voxel={voxel}"]), holdout=10, time_offset=0.0 if c is None else float(c["dt"]))
if c is not None:
    run.cam.T_imu_cam = c["T"]
if deg:
    run.cam.T_imu_cam = np.array(run.cam.T_imu_cam) @ np.block([[rot("y", np.radians(deg)), np.zeros((3, 1))], [np.zeros((1, 3)), 1]])
poses, held, frame, t0 = [], {}, run.frame, time.time()

def offer(k):
    if k % 10 == 0:
        m_ = camera_motion(run.lio, run.cam, float(run.stamps[k]))
        n = len(run.held)
        frame(k)
        if m_ is not None and len(run.held) > n:
            held[k] = (m_[0], run.held[-1][2])
    elif k % every == 0:
        frame(k)

run.frame = offer
for i, scan in enumerate(m.scans(0, stop)):
    if run.step(scan):
        poses.append(np.r_[run.stamps[min(run.k_img, len(run.stamps) - 1)], np.asarray(run.lio.state_at(scan.t_end)[0])[:3].ravel()])
    if i % 300 == 0:
        print(i, len(run.map), round(time.time() - t0), "s", flush=True)
print(json.dumps(run.summary()), flush=True)
d = run.map.extract(min_hits=1)
np.savez(out, **{k: np.asarray(v) for k, v in d.items()}, trajectory=np.array(poses), held_k=np.array(sorted(held)),
         held_T=np.array([held[k][0] for k in sorted(held)]), held_e2=np.array([held[k][1] for k in sorted(held)]), voxel=voxel)
