"""The IMU stream stops for a while, the scans go on, and one of them is lost at the same time.
usage: exp2 name hole_s [every_s]"""
import sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import *

name, holes, every = sys.argv[1], [float(x) for x in sys.argv[2].split(",")], float(sys.argv[3]) if len(sys.argv) > 3 else 4.0
imu, ia, scans, sa = rebase(name)
last = scans[-1][1]
out = {}
for h in holes:
    for t in np.arange(7.3, last - h - 3.2, every):
        lead = 7.0
        ref = replay(imu, ia, scans, sa, t - lead, t + h + 3)
        keep = (imu[:, 0] < t) | (imu[:, 0] >= t + h)
        inside = [k for k, s in enumerate(scans) if s[0] >= t and s[1] <= t + h]
        for what, drop in (("no scan lost", ()), ("second scan lost", inside[1:2]), ("middle scan lost", inside[len(inside) // 2:len(inside) // 2 + 1])):
            r = replay(imu[keep], ia[keep], scans, sa, t - lead, t + h + 3, drop=set(drop))
            e = compare(r, ref)
            m = (imu[:, 0] >= t - 0.8) & (imu[:, 0] < t)
            out.setdefault((h, what), []).append((t, e[-1, 1], e[-1, 2], sum(not p[2] for p in r if p[6]), np.linalg.norm(imu[m, 1:4].mean(0))))
for (h, what), v in out.items():
    v = np.array(v)
    bad = v[(v[:, 1] > 0.1) | (v[:, 2] > 3)]
    print(f"{name} hole {h:.1f} s, {what:18s}: {len(v)} runs, not recovered after 3 s: {len(bad)}", [(round(b[0], 1), round(b[1], 2), round(b[2], 1), int(b[3])) for b in bad][:8], flush=True)
