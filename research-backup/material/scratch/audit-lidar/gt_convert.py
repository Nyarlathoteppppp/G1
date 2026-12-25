"""GrandTour (real MID-360, ANYmal, upside-down) -> repo cdrbin. usage: root out t_start t_end [acc_unit]"""
import sys, pathlib; sys.path.insert(0, str(pathlib.Path(__file__).parent))
import zarr, numpy as np
from cdr import Writer
root, out, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
P = zarr.open(f'{root}/x/livox_points/livox_points', mode='r'); I = zarr.open(f'{root}/x/livox_imu/livox_imu', mode='r')
ts = P['timestamp'][:]; v = P['valid'][:, 0]; it = I['timestamp'][:]; g = I['ang_vel'][:]; a = I['lin_acc'][:]
rel = ts - ts[0]; use = np.flatnonzero((rel >= t0) & (rel < t1))
w = Writer(out)
# exact integer ns: use per-point absolute ns (float64, 256 ns resolution) and scan stamp from the first point
B = 128
for s in range(use[0], use[-1] + 1, B):
    e = min(s + B, use[-1] + 1)
    X = P['points'][s:e]; T = P['time'][s:e]; IN = P['intensity'][s:e]; L = P['line'][s:e]
    for k in range(e - s):
        n = v[s + k]; stamp = int(round(ts[s + k] * 1e9))
        w.cloud(stamp, X[k, :n], IN[k, :n], L[k, :n], (T[k, :n] - ts[s + k] * 1e9))
sel = (it >= ts[use[0]] - 0.02) & (it <= ts[use[-1]] + 0.2)
for tt, gg, aa in zip(it[sel], g[sel], a[sel]):
    w.imu(int(round(tt * 1e9)), gg, aa)
w.close(); print('scans', len(use), 'imu', sel.sum(), 'first scan abs', repr(ts[use[0]]))
