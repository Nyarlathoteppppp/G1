"""Replay of a recording like the control process sees it: messages have arrival times, a scan waits at most `imu_wait` for
the IMU data that belong to it. The delivery of the IMU can be disturbed."""
import sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from load_bag import load
from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, rotation_angle

OFFSET = 0.0087


def rebase(name):
    imu, ia, scans, sa = load(name)
    t = scans[0][0]
    imu = imu.copy(); imu[:, 0] -= t
    return imu, ia - t, [(a - t, b - t, x, r) for a, b, x, r in scans], sa - t


def replay(imu, ia, scans, sa, start, stop, wait=0.03, cost=0.02, drop=(), cfg=None, every=None):
    """imu rows in the order of arrival `ia`. `cost`: computing time of a scan. `drop`: indices of scans that never arrive."""
    cfg = cfg or g1.core_config().lio
    lio = _core.Lio(cfg)
    imu = imu.copy(); imu[:, 0] -= OFFSET                 # like CoreConfig.imu_delay
    fed, out, free, last = 0, [], -1e9, -np.inf
    a0 = np.searchsorted(ia, start)
    fed = a0
    for k, (t0, t1, xyz, rel) in enumerate(scans):
        if t0 < start + 0.6 or t1 > stop or k in drop:
            continue
        now = max(free, sa[k])
        end = now + wait
        # wait for the IMU
        while True:
            j = np.searchsorted(ia, now, "right")
            if j > fed:
                lio.add_imu_batch(imu[fed:j]); last = max(last, imu[fed:j, 0].max()); fed = j      # `add_imu` refuses what is not newer
            if last >= t1 or now >= end:
                break
            now += 0.002
        r = lio.process(t0, t1, xyz, rel)
        free = now + cost
        if r.just_levelled:
            out.clear()
        out.append((r.t, np.asarray(r.T_world_imu).copy(), r.ok, r.distorted, r.rejected, r.imu_gap, r.levelled, r.matched / max(1, r.points_match), k, r.position_sigma))
    return out


def compare(a, ref):
    ref = {round(p[0], 3): p for p in ref}
    e = []
    for p in a:
        q = ref.get(round(p[0], 3))
        if q is None or not p[6]:
            continue
        D = inv(q[1]) @ p[1]
        e.append((p[0], np.linalg.norm(D[:3, 3]), np.degrees(rotation_angle(D[:3, :3]))))
    return np.array(e)
