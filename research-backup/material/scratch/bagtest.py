import sys, time, numpy as np
from realtime.sensors.bag import BagReplay
b = BagReplay(sys.argv[1]); print(b.info, round(b.duration, 1))
t = time.time(); n = {}; first = {}
for e in b.events(("imu", "scan"), 0, 12):
    n[e.kind] = n.get(e.kind, 0) + 1; first.setdefault(e.kind, e)
s = first["scan"].data; print(n, "read s", round(time.time() - t, 2)); print("imu", first["imu"].data, "scan", s.t0, s.t_end - s.t0, s.xyz.shape, np.percentile(np.linalg.norm(s.xyz, axis=1), [1, 50, 99]))
