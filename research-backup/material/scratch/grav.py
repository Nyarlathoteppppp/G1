import sys, numpy as np
from realtime import _core
from realtime.config import g1
from realtime.sensors.bag import BagReplay
from realtime.benchmarks.lio_bag import run, floor_profile, apply_overrides
bag = sys.argv[1]; cfg = g1.core_config().lio; cfg.lidar_time_offset = 0.0087; apply_overrides(cfg, sys.argv[2:])
b = BagReplay(bag); lio = _core.Lio(cfg); rows = []; pend = []; last = -1; k = 0; poses=[]; clouds=[]
for e in b.events(("imu", "scan")):
    if e.kind == "imu": lio.add_imu_batch(e.data[None]); last = e.data[0]
    else: pend.append(e.data)
    while pend and last >= pend[0].t_end + cfg.lidar_time_offset:
        s = pend.pop(0); r = lio.process(s.t0, s.t_end, s.xyz, s.rel_time); k += 1
        if r.just_levelled: poses.clear(); clouds.clear(); print("levelled at scan", k, "g", np.round(r.gravity, 4), "ba", np.round(r.accel_bias, 4))
        if r.ok:
            poses.append((r.t, np.asarray(r.T_world_imu))); clouds.append((len(poses) - 1, lio.last_points_imu().copy()))
        if k % 60 == 0:
            g = np.asarray(r.gravity); P = np.asarray(lio.covariance)
            print(k, "g tilt deg", np.round(np.degrees(np.arctan2(g[:2], -g[2])), 3), "|g|", round(np.linalg.norm(g), 4), "sig deg", np.round(np.degrees(np.sqrt(np.diag(P)[15:17]) / 9.8), 3), "ba", np.round(r.accel_bias, 3), "bg", np.round(r.gyro_bias, 4))
f = floor_profile(poses, clouds[::5] if False else clouds, g1.core_config().sensor_height)
# mean floor normal over the run, world frame
import collections
A = []
for i, pts in clouds[::10]:
    T = poses[i][1]; w = pts @ T[:3, :3].T + T[:3, 3]; d = w - T[:3, 3]; m = (np.linalg.norm(d[:, :2], axis=1) < 3) & (abs(d[:, 2] + 1.276) < 0.25); q = w[m]
    if len(q) < 200: continue
    for _ in range(4):
        X = np.column_stack([q[:, :2] - T[:2, 3], np.ones(len(q))]); c = np.linalg.lstsq(X, q[:, 2], rcond=None)[0]; e = q[:, 2] - X @ c; q = q[abs(e) < max(.015, 2 * np.median(abs(e)))]
    A.append(c[:2])
A = np.degrees(np.array(A)); print("floor slope world deg (x,y): mean", A.mean(0).round(3), "std", A.std(0).round(3), "n", len(A))
