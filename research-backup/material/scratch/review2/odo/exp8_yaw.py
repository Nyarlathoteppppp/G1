import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import *
for name in ("run", "spin"):
    imu, ia, scans, sa = rebase(name)
    ref = replay(imu, ia, scans, sa, 0.0, 1e9)
    t = np.array([p[0] for p in ref]); T = np.array([p[1] for p in ref])
    f = np.einsum("nij,j->ni", T[:, :3, :3], np.asarray(g1.T_BODY_IMU)[:3, :3].T[:, 0])
    yaw = np.unwrap(np.arctan2(f[:, 1], f[:, 0]))
    # rate averaged over 1 s before t and over 1.9 s after it
    print(name, "rate of the last second / the way turned in the next 1.9 s minus the prediction")
    worst = []
    for i in range(12, len(t) - 20):
        r = (yaw[i] - yaw[i - 10]) / (t[i] - t[i - 10])
        d = yaw[i + 19] - yaw[i] - r * (t[i + 19] - t[i])
        worst.append((abs(d), round(t[i], 1), round(r, 2)))
    worst.sort(reverse=True)
    w = np.array([x[0] for x in worst])
    print(" |error of the prediction| rad p50/90/95/99/max", np.round(np.percentile(w, [50, 90, 95, 99, 100]), 2), "rates p50/p95", np.round(np.percentile([abs(x[2]) for x in worst], [50, 95, 100]), 2), worst[:5])
    p = T[:, :3, 3]
    e = [np.linalg.norm(p[i + 19, :2] - p[i, :2] - (p[i, :2] - p[i - 10, :2]) * 1.9) for i in range(12, len(t) - 20)]
    print(" error of the position m p50/90/95/99/max", np.round(np.percentile(e, [50, 90, 95, 99, 100]), 2))
