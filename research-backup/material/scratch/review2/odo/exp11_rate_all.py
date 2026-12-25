"""Share of raw IMU samples above the limit of the gate, over all recordings of the real G1; speed from the odometry."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import *
import os
for f in sorted(Path("/home/user/data/hr2kilo").glob("*.bag")):
    name = f.stem
    imu, ia, scans, sa = rebase(name)
    out = replay(imu, ia, scans, sa, 0.0, 1e9)
    t = np.array([p[0] for p in out]); P = np.array([p[1][:3, 3] for p in out])
    v = np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1) / np.diff(t)
    v = np.convolve(v, np.ones(10) / 10, "same")
    T = [p[1] for p in out]
    i = np.clip(np.searchsorted(t, imu[:, 0] - OFFSET), 0, len(t) - 1)
    up = np.array([M[2, :3] for M in T])[i]                    # world vertical in the IMU frame
    w = imu[:, 1:4]
    r = np.sqrt(np.maximum(0, (w ** 2).sum(1) - (w * up).sum(1) ** 2))
    m = imu[:, 0] > t[0]
    print(name, f"{imu[-1, 0]:.0f} s, speed m/s p50/95/max", np.round(np.percentile(v, [50, 95, 100]), 2), "| roll/pitch rate p99/99.9/max", np.round(np.percentile(r[m], [99, 99.9, 100]), 2),
          "| samples > 2.5:", int((r[m] > 2.5).sum()), "of", int(m.sum()), "in", len(set(np.round(imu[m, 0][r[m] > 2.5], 1))), "separate 0.1 s", "speeds there", np.round(v[np.clip(i[m][r[m] > 2.5], 0, len(v) - 1)], 2)[:12], flush=True)
