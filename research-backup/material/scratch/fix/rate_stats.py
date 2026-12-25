"""Roll/pitch rate of the head on recordings of a real G1 that walks normally: raw, and mean of the rate vector over some time. The largest
values and how often a limit would be passed. Also: when would a fall be noticed (rod that tips over from standing, IMU at 1.2 m)."""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review2/odo")
from load_bag import load
from realtime.config import g1
up = np.asarray(g1.T_BODY_IMU)[:3, :3].T[:, 2]
print("recording        seconds | raw max | mean over 25 ms, 50 ms, 75 ms, 100 ms, 150 ms, 200 ms: largest value [rad/s]")
for name in ("run", "spin", "short_corridor", "long_corridor"):
    imu, *_ = load(name)
    w = imu[:, 1:4]; h = w - np.outer(w @ up, up)
    m = lambda n: np.linalg.norm(np.column_stack([np.convolve(h[:, i], np.ones(n) / n, "valid") for i in range(3)]), axis=1)
    e = np.flatnonzero(np.diff(np.r_[0, (np.linalg.norm(h, axis=1) > 2.5).astype(int), 0]))
    print(f"{name:15s} {imu[-1,0]-imu[0,0]:8.0f} | {m(1).max():.2f} ({len(e)//2} times over 2.5, longest {5*(e[1::2]-e[::2]).max() if len(e) else 0} ms) |", " ".join(f"{m(n).max():.2f}" for n in (5, 10, 15, 20, 30, 40)))
