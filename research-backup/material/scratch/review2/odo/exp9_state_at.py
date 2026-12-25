"""Error of the predicted pose shortly after a hole in the IMU data, before the next scan is in. Real recording, the reference is
the same prediction with all IMU data."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import *
from realtime import _core

name = sys.argv[1]
imu, ia, scans, sa = rebase(name)
rows = imu.copy(); rows[:, 0] -= OFFSET
out = {}
rng = np.random.default_rng(0)
start = 0.0
lio = _core.Lio(g1.core_config().lio)
other = {}
up = np.asarray(g1.T_BODY_IMU)[:3, :3].T[:, 2]
fwd = np.asarray(g1.T_BODY_IMU)[:3, :3].T[:, 0]
cases = (0.0, 0.06, 0.1, 0.15, 0.2, 0.3, 0.8)
# one filter per hole length, each gets all data up to the hole, is asked, and is then replaced
import copy
end = scans[-1][1]
for t in np.arange(8.0, end - 2, 1.7):
    k = [i for i, s in enumerate(scans) if s[1] <= t][-1]           # the last scan that has been registered
    first = [i for i, s in enumerate(scans) if s[0] >= t - 6.0][0]
    a = scans[k][1] + 0.005                                          # the hole begins right after it
    def predict(h, at):
        lio = _core.Lio(g1.core_config().lio)
        for s in scans[first:k + 1]:
            pass
        r = rows[(rows[:, 0] > scans[first][0] - 0.7) & (rows[:, 0] <= at) & ((rows[:, 0] < a) | (rows[:, 0] >= a + h))]
        lio.add_imu_batch(r[r[:, 0] <= scans[k][1] + 0.004])
        for s in scans[first:k + 1]:
            lio.process(*s)
        lio.add_imu_batch(r[r[:, 0] > scans[k][1] + 0.004])
        T, v, w, age = lio.state_at(at)
        return np.asarray(T), np.asarray(v)
    for h in cases[1:]:
        at = a + h + 0.02
        T, v = predict(h, at)
        R, vr = predict(0.0, at)
        y = lambda T: np.arctan2((T[:3, :3] @ fwd)[1], (T[:3, :3] @ fwd)[0])
        dyaw = (y(T) - y(R) + np.pi) % (2 * np.pi) - np.pi
        tilt = lambda T: np.arccos(np.clip((T[:3, :3] @ up)[2], -1, 1))
        out.setdefault(h, []).append((abs(dyaw), tilt(T), tilt(R), np.linalg.norm(T[:3, 3] - R[:3, 3]), np.linalg.norm(v - vr)))
print(name)
for h, v in out.items():
    v = np.array(v)
    print(f" hole {h * 1e3:4.0f} ms, {len(v)} times: heading error rad p50 {np.median(v[:, 0]):.3f} p95 {np.percentile(v[:, 0], 95):.3f} max {v[:, 0].max():.3f} | tilt rad p95 {np.percentile(v[:, 1], 95):.3f} max {v[:, 1].max():.3f} (true max {v[:, 2].max():.3f}) | "
          f"position m p95 {np.percentile(v[:, 3], 95):.3f} max {v[:, 3].max():.3f} | speed m/s p95 {np.percentile(v[:, 4], 95):.2f} max {v[:, 4].max():.2f}", flush=True)
