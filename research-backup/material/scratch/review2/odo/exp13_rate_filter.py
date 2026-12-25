"""Roll/pitch rate of the head on all recordings of a real G1: raw sample, mean over 50 and 100 ms, shortest time above the limit."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import *
up = np.asarray(g1.T_BODY_IMU)[:3, :3].T[:, 2]          # upright within 0.2 rad, good enough here
for name in ("run", "spin", "short_corridor", "long_corridor"):
    imu, *_ = rebase(name)
    w = imu[:, 1:4] - np.median(imu[:, 1:4], 0) * 0
    h = w - np.outer(w @ up, up)
    r = np.linalg.norm(h, axis=1)
    def mean(n):
        k = np.ones(n) / n
        return np.linalg.norm(np.column_stack([np.convolve(h[:, i], k, "valid") for i in range(3)]), axis=1)
    over = r > 2.5
    e = np.flatnonzero(np.diff(np.r_[0, over.astype(int), 0]))
    runs = (e[1::2] - e[::2]) * 5
    print(f"{name:15s} raw max {r.max():.2f} rad/s, samples over 2.5: {over.sum()}, longest time over it {runs.max() if len(runs) else 0} ms | mean over 50 ms: max {mean(10).max():.2f} | over 100 ms: max {mean(20).max():.2f} | over 150 ms: max {mean(30).max():.2f}")
