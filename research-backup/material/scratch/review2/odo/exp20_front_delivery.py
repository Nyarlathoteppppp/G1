"""Disturbed delivery of the IMU of a recording through the real FrontEnd (scan waits at most 30 ms for its IMU data, like the control
process): share of scans that reach the map, longest time without one, restarts of the odometry, end error against the undisturbed run."""
import sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import rebase, OFFSET
from realtime.config import g1
from realtime.geometry import inv, rotation_angle
from realtime.runtime.front import FrontEnd
from realtime.sensors.types import LidarScan

name, start, stop = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
imu, ia, scans, sa = rebase(name)


def run(ia, drop=(), wait=0.03, cost=0.02, keep=None):
    rows, ia = (imu, ia) if keep is None else (imu[keep], ia[keep])
    f = FrontEnd(g1.core_config(), session=1.0)
    fed, free, last, out = np.searchsorted(ia, start), -1e9, -np.inf, []
    shift = OFFSET - f.cfg.imu_delay if hasattr(f.cfg, "imu_delay") else 0.0
    for k, (t0, t1, xyz, rel) in enumerate(scans):
        if t0 < start + 0.6 or t1 > stop or k in drop:
            continue
        now = max(free, sa[k]); end = now + wait
        while True:
            j = np.searchsorted(ia, now, "right")
            if j > fed:
                b = rows[fed:j].copy(); b[:, 0] -= shift
                f.on_imu(b); last = max(last, b[:, 0].max()); fed = j
            if last >= t1 or now >= end:
                break
            now += 0.002
        o, packet = f.on_scan(LidarScan(t0, t1, xyz, rel))
        free = now + cost
        if packet is not None:
            out.append((packet.t, packet.session, np.asarray(packet.T_odom_imu).copy()))
    return f, out


def show(what, f, out, ref):
    t = np.array([o[0] for o in out])
    n = sum(1 for a, b, *_ in scans if a >= start + 0.6 and b <= stop)
    gap = np.diff(np.r_[start + 0.6, t, stop]).max() if len(t) else stop - start
    r = {round(o[0], 2): o[2] for o in ref}
    e = [np.linalg.norm((inv(r[round(o[0], 2)]) @ o[2])[:3, 3]) for o in out[-5:] if round(o[0], 2) in r and o[1] == 1.0]
    print(f"{what:28s} used {len(out):4d} of {n}, longest pause {gap:5.2f} s, odometry restarted {f.lat.events('odometry_restarted')} times, end error {max(e) if e else float('nan'):.3f} m", flush=True)


f, ref = run(ia)
show("as recorded", f, ref, ref)
for ms in (40, 60, 70, 80, 90, 100, 120):
    show(f"IMU later by {ms} ms", *run(ia + ms / 1e3), ref)
for ms in (100, 120, 150, 200):
    show(f"IMU in bursts of {ms} ms", *run(np.ceil(ia / (ms / 1e3)) * ms / 1e3), ref)
