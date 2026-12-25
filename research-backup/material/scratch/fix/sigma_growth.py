"""How fast does the odometry's position uncertainty grow on real recordings? One row per recording: share of the scans for which the
variance has grown by more than (limit)^2 within 2.3 s and within 25 s. usage: sigma_growth.py NAME [SECONDS]"""
import sys
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review2/odo")
from load_bag import load
from realtime.config import g1
from realtime.runtime.front import FrontEnd
from realtime.sensors.types import LidarScan

name, start, seconds = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
imu, ia, scans, sa = load(name)
front = FrontEnd(g1.core_config()) if hasattr(g1, "core_config") else None
scans = [s for s in scans if s[0] >= scans[0][0] + start]
k, rows, begin = int(np.searchsorted(imu[:, 0], scans[0][0] - 2.0)), [], scans[0][0]
for t0, t1, xyz, rel in scans:
    if t1 - begin > seconds:
        break
    j = int(np.searchsorted(imu[:, 0], t1 + 0.006))
    front.on_imu(imu[k:j]); k = j
    out, p = front.on_scan(LidarScan(t0, t1, xyz, rel))
    if p is not None:
        rows.append((p.t - begin, p.sigma, bool(p.trusted), front.drift_sigma))
r = np.array(rows, float)
t, v = r[:, 0], r[:, 1] ** 2
def growth(w):
    out = np.zeros(len(t))
    for i in range(len(t)):
        m = (t >= t[i] - w) & (t <= t[i])
        out[i] = np.sqrt(max(0.0, v[i] - v[m].min()))
    return out
print(name, start, f"{t[-1]:.0f} s, sigma {r[0,1]:.3f} -> {r[-1,1]:.3f} m, untrusted {int((r[:,2]==0).sum())} of {len(r)}")
for w in (2.3, 25.0):
    g = growth(w)
    print(f"  growth within {w:4.1f} s: P50 {np.median(g):.4f} P90 {np.percentile(g,90):.4f} P99 {np.percentile(g,99):.4f} max {g.max():.4f} m;  share above 1/2/3/5 cm: " + " ".join(f"{100*(g>x).mean():.1f}%" for x in (.01,.02,.03,.05)))
np.save(f"/tmp/claude-0/s/952302915169/scratchpad/fix/sigma_{name}_{start:.0f}.npy", r)
