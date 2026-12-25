import pickle, sys, time, zlib
import numpy as np
from realtime import _core
from realtime.calibration.pairs import thin
from realtime.geometry import transform
from realtime.runtime.messages import ScanPacket
f = open(sys.argv[1], "rb"); ps = []
while len(ps) < 220:
    e = pickle.load(f)
    if e[0] == "packet": ps.append(ScanPacket.read(np.frombuffer(zlib.decompress(e[2]), np.uint8)))
ps = ps[200:220]
print("points per scan", [len(p.points) for p in ps[:3]], "packet", [len(p.points.base) if p.points.base is not None else None for p in ps[:2]])
def clock(name, fn, n=7):
    ms = []
    for _ in range(n):
        a = time.perf_counter(); r = fn(); ms.append(1e3 * (time.perf_counter() - a))
    print(f"{name:28s} {np.median(ms):7.2f} ms"); return r
w = clock("transform 20 scans", lambda: [transform(p.T_odom_imu, p.points).astype(np.float32) for p in ps])
c = clock("concatenate", lambda: np.concatenate(w))
a = clock("thin 3 cm", lambda: thin(c, 0.03))
b = clock("voxel_filter 3 cm", lambda: _core.voxel_filter(c, 0.03))
print(len(c), len(a), len(b))
q = clock("voxel_filter per scan", lambda: [_core.voxel_filter(x, 0.03) for x in w])
print(sum(map(len, q)))
