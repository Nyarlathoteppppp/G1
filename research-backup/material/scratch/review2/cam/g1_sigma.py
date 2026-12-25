"""Public recording of a real G1 (HR2-KILO, MID-360, joint angles; no camera): how fast does the position uncertainty of the odometry grow while it
walks in real corridors? The camera monitor compares images over windows in which it takes the odometry as exact.
usage: g1_sigma.py BAG [START STOP]"""
import sys, time
import numpy as np
from realtime.config import g1
from realtime.runtime.front import FrontEnd
from realtime.runtime.latency import LatencyRecorder
from realtime.sensors.bag import BagReplay
import inspect
TOPICS = {"/livox/imu": "imu", "/livox/lidar": "scan", "/g1/joint_state": "joints"}
bag = BagReplay(sys.argv[1], topics=TOPICS)
start, stop = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (0.0, None)
cfg = g1.core_config(); cfg.imu_delay = 0.0087
front = FrontEnd(cfg)
up = np.asarray(cfg.T_body_imu)[:3, :3]
imu_until, waiting, k, rows, wall = -np.inf, [], 0, [], time.time()
for e in bag.events(("imu", "scan", "joints"), start, stop):
    if e.kind == "imu":
        front.on_imu(e.data[None]); imu_until = e.data[0] - cfg.imu_delay
    elif e.kind == "joints":
        k += 1
        if k % 4 == 0:
            front.on_feet(e.data.t - cfg.imu_delay, e.data.position.reshape(2, 3) @ up, e.data.velocity.reshape(2, 3) @ up)
    else:
        waiting.append(e.data)
    while waiting and imu_until >= waiting[0].t_end:
        p = front.on_scan(waiting.pop(0))[1]
        if p is not None:
            rows.append((p.t, p.sigma, p.trusted, *p.T_odom_imu[:3, 3]))
r = np.array(rows, float); t, v = r[:, 0], r[:, 1] ** 2
g = np.array([np.sqrt(max(0.0, v[i] - v[max(0, np.searchsorted(t, t[i] - 2.3)):i + 1].min())) for i in range(len(t))])
g25 = np.array([np.sqrt(max(0.0, v[i] - v[max(0, np.searchsorted(t, t[i] - 25.0)):i + 1].min())) for i in range(len(t))])
way = np.linalg.norm(np.diff(r[::5, 3:5], axis=0), axis=1).sum()
print(f"{sys.argv[1].split('/')[-1]}: {len(r)} scans, {t[-1] - t[0]:.0f} s, about {way:.0f} m, untrusted {int((r[:, 2] == 0).sum())}, wall {time.time() - wall:.0f} s")
print("growth of the position sigma within 2.3 s [cm] p50/p95/p99/max", np.round(100 * np.percentile(g, [50, 95, 99, 100]), 2), "| share above 2 cm:", round(float((g > 0.02).mean()), 4))
print("growth within 25 s (window of the tracker) [cm] p50/p95/p99/max", np.round(100 * np.percentile(g25, [50, 95, 99, 100]), 2), "| share above 5 cm:", round(float((g25 > 0.05).mean()), 4))
