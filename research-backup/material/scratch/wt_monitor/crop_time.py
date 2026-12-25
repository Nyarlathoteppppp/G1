import pickle, sys, time, zlib
from dataclasses import replace
import numpy as np
from realtime import _core
from realtime.calibration.pairs import thin
from realtime.geometry import transform, inv
from realtime.runtime.messages import ScanPacket
from realtime.sensors.camera_file import named_camera
from realtime.sensors.camera_utils import core_camera
f = open(sys.argv[1], "rb"); ps = []
while len(ps) < 220:
    e = pickle.load(f)
    if e[0] == "packet": ps.append(ScanPacket.read(np.frombuffer(zlib.decompress(e[2]), np.uint8)))
ps = ps[200:220]
cam = named_camera("forward", (320, 240))
wide = replace(cam, K=cam.K * np.array([[0.85, 1, 1], [1, 0.85, 1], [1, 1, 1]]))
core, corew = core_camera(cam), core_camera(wide)
T_wc = ps[10].T_odom_imu @ cam.T_imu_cam
def clock(name, fn, n=9):
    ms = []
    for _ in range(n):
        a = time.perf_counter(); r = fn(); ms.append(1e3 * (time.perf_counter() - a))
    print(f"{name:34s} {np.median(ms):7.2f} ms"); return r
def crop(core):
    out = []
    for p in ps:
        T = (inv(T_wc) @ p.T_odom_imu).astype(np.float32)
        q = p.points @ T[:3, :3].T + T[:3, 3]
        out.append(q[np.isfinite(core.project(q)[:, 0])])
    return np.concatenate(out)
def crop2(core):
    out = []
    for p in ps:
        T = (inv(T_wc) @ p.T_odom_imu).astype(np.float32)
        q = p.points @ T[:3, :3].T + T[:3, 3]
        q = q[(q[:, 2] > 0.3) & (q[:, 2] < 11)]
        out.append(q[np.isfinite(core.project(q)[:, 0])])
    return np.concatenate(out)
a = clock("crop by projection, exact", lambda: crop(core)); b = clock("crop by projection, wide", lambda: crop(corew)); c = clock("front half first, wide", lambda: crop2(corew))
print(len(a), len(b), len(c))
t = clock("thin wide", lambda: thin(c, 0.03)); print(len(t))
q = ps[0].points
clock("project one scan", lambda: core.project(q))
clock("transform one scan float32", lambda: q @ T_wc[:3, :3].astype(np.float32).T + T_wc[:3, 3].astype(np.float32))
clock("transform one scan", lambda: transform(T_wc, q))
