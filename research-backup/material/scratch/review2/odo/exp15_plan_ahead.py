"""Normal data, nothing lost: the planner asks at time t for the pose at t + 0.08 s (control_latency). How good is the answer? The
reference is what the odometry says about that time later (state_at with all IMU data up to there)."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import *
from realtime import _core
from realtime.geometry import yaw_of
up = np.asarray(g1.T_BODY_IMU)[:3, :3].T[:, 2]
fwd = np.asarray(g1.T_BODY_IMU)[:3, :3].T[:, 0]
yaw = lambda T: np.arctan2((T[:3, :3] @ fwd)[1], (T[:3, :3] @ fwd)[0])
for name in ("run", "spin"):
    imu, ia, scans, sa = rebase(name)
    imu = imu.copy(); imu[:, 0] -= OFFSET
    lio = _core.Lio(g1.core_config().lio)
    ev = sorted([(a, 0, k) for k, a in enumerate(ia)] + [(a + 0.02, 1, k) for k, a in enumerate(sa)] + [(t, 2, 0) for t in np.arange(8.013, ia[-1] - 1, 0.1)])
    asked, res, levelled = {}, {a: [] for a in (0.0, 0.08)}, False
    pending = []
    for now, kind, k in ev:
        if kind == 0:
            lio.add_imu_batch(imu[k:k + 1])
            while pending and imu[k, 0] >= pending[0][0]:
                te, ahead, T, v = pending.pop(0)
                s = lio.state_at(te)
                R, vr = np.asarray(s[0]), np.asarray(s[1])
                d = (yaw(T) - yaw(R) + np.pi) % (2 * np.pi) - np.pi
                res[ahead].append((abs(d), np.linalg.norm(T[:2, 3] - R[:2, 3]), np.linalg.norm(v[:2] - vr[:2]), abs(np.arccos(np.clip((T[:3, :3] @ up)[2], -1, 1)) - np.arccos(np.clip((R[:3, :3] @ up)[2], -1, 1)))))
        elif kind == 1:
            lio.process(*scans[k])
        else:
            for ahead in (0.0, 0.08):
                s = lio.state_at(now + ahead)
                if s is not None:
                    pending.append((now + ahead, ahead, np.asarray(s[0]).copy(), np.asarray(s[1]).copy()))
            pending.sort(key=lambda p: p[0])
    for a, r in res.items():
        r = np.array(r)
        print(f"{name} asked {a * 1e3:.0f} ms ahead, {len(r)} times: heading rad p50 {np.median(r[:, 0]):.4f} p95 {np.percentile(r[:, 0], 95):.4f} max {r[:, 0].max():.4f} | position m p50 {np.median(r[:, 1]):.4f} p95 {np.percentile(r[:, 1], 95):.4f} max {r[:, 1].max():.4f} | "
              f"speed m/s p50 {np.median(r[:, 2]):.3f} p95 {np.percentile(r[:, 2], 95):.3f} max {r[:, 2].max():.3f} | tilt rad p95 {np.percentile(r[:, 3], 95):.4f} max {r[:, 3].max():.4f}")
