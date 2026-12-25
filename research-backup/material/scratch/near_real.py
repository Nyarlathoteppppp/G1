"""Depth camera against the ground that the MID-360 has mapped, real data. Saves one row per block and frame."""
import sys, numpy as np, cv2
from pathlib import Path
from realtime import _core
from realtime.sensors.grandtour import GrandTourMission, _matrix
from realtime.benchmarks.lio_grandtour import make_config
name, stop = sys.argv[1], int(sys.argv[2])
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
B = _matrix(m.tf["box_base"])
X = _matrix(m.tf["livox_imu"]) @ B @ np.linalg.inv(_matrix(m.tf[name]))        # T_imu_cam
K = m._yaml(f"{name}_caminfo")["camera_info"]["K"]
fx, fy, cx, cy = K[0], K[4], K[2], K[5]
td = m.image_stamps(name)
lio, imu = _core.Lio(make_config(m, [])), m.imu()
cell, k, buf, rows = 0.05, 0, [], []
u, v = np.meshgrid(np.arange(848), np.arange(480))
for n, scan in enumerate(m.scans(0, stop)):
    j = np.searchsorted(imu[:, 0], scan.t_end + 0.006)
    lio.add_imu_batch(imu[k:j]); k = j
    r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
    if not r.ok or not r.levelled:
        buf.clear(); continue
    T = np.asarray(r.T_world_imu)
    p = lio.last_points_imu() @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)
    near = np.linalg.norm(p[:, :2] - T[:2, 3], axis=1) < 5
    buf.append(p[near]); buf[:] = buf[-60:]
    if n % 10 or len(buf) < 40: continue
    i = int(np.searchsorted(td, r.t, "right")) - 1
    if i < 0 or r.t - td[i] > 0.09: continue
    Tc = lio.pose_at(td[i])
    if Tc is None: continue
    z = cv2.imread(str(Path(m.root) / "img" / name / f"{i:06d}.png"), cv2.IMREAD_UNCHANGED)[4::8, 4::8].astype(np.float32) * 1e-3
    uu, vv = u[4::8, 4::8], v[4::8, 4::8]
    ok = (z > 0.25) & (z < 4)
    d = z[ok]; c = np.stack([(uu[ok] - cx) / fx * d, (vv[ok] - cy) / fy * d, d], 1)
    b = c @ X[:3, :3].T + X[:3, 3]
    w = b @ np.asarray(Tc)[:3, :3].T + np.asarray(Tc)[:3, 3]
    # ground of the LiDAR: cells of 5 cm with a small spread of heights
    q = np.vstack(buf); key = np.floor(q[:, :2] / cell).astype(np.int64); key = (key[:, 0] + 100000) * 1000000 + key[:, 1] + 100000
    o = np.argsort(key); kk, zz = key[o], q[o, 2]
    uq, s, cnt = np.unique(kk, return_index=True, return_counts=True)
    mean = np.add.reduceat(zz, s) / cnt; sq = np.add.reduceat(zz.astype(float) ** 2, s) / cnt - mean ** 2
    hi, lo = np.maximum.reduceat(zz, s), np.minimum.reduceat(zz, s)
    good = (cnt >= 8) & (np.sqrt(np.maximum(sq, 0)) < 0.03) & (hi - lo < 0.15)
    kw = np.floor(w[:, :2] / cell).astype(np.int64); kw = (kw[:, 0] + 100000) * 1000000 + kw[:, 1] + 100000
    a = np.searchsorted(uq, kw); a[a == len(uq)] = 0
    hit = (uq[a] == kw) & good[a]
    dz = w[:, 2] - mean[a]
    low = mean[a] < T[2, 3] - 0.5                  # floor, not a table
    f = hit & low
    rows.append(np.column_stack([np.full(f.sum(), n), d[f], dz[f], b[f], uu[ok][f], vv[ok][f]]))
R = np.vstack(rows).astype(np.float32)
np.save(f"/tmp/claude-0/s/952302915169/scratchpad/near/{name}.npy", R)
print(name, "frames", len(rows), "pairs", len(R), "cam in imu", np.round(X[:3, 3], 3), "axis", np.round(X[:3, 2], 3))
for a, b in ((0.3, 0.6), (0.6, 1), (1, 1.5), (1.5, 2), (2, 2.5), (2.5, 3), (3, 4)):
    s = (R[:, 1] >= a) & (R[:, 1] < b)
    if s.sum() > 100:
        x = R[s, 2]; near = np.abs(x) < 0.15
        print(f"  {a:3.1f}-{b:3.1f} m  n {s.sum():7d}  median {np.median(x)*100:6.2f} cm  robust sigma {1.4826*np.median(np.abs(x-np.median(x)))*100:5.2f} cm  |dz|>6cm {np.mean(np.abs(x)>0.06)*100:5.2f}%  >15cm {np.mean(~near)*100:5.2f}%")
