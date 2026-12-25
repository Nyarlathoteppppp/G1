"""The control half on real data (GrandTour, ANYmal: MID-360 and RealSense depth), with a map without the camera beside it.
near_map.py CAMERA START STOP [roll pitch lift]   injected error of the mounting [deg], [m]"""
import sys, time; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/snap/near1")
import numpy as np, cv2
from pathlib import Path
from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.runtime.front import FrontEnd
from realtime.sensors.grandtour import GrandTourMission, _matrix
from realtime.benchmarks.lio_grandtour import make_config
name, start, stop = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
inject = [float(v) for v in sys.argv[4:7]] or [0.0, 0.0, 0.0]
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
B = _matrix(m.tf["box_base"])
T_imu_box = _matrix(m.tf["livox_imu"])
T_imu_body = T_imu_box @ np.diag([1.0, -1, -1, 1])     # the box frame points down
X = T_imu_box @ B @ np.linalg.inv(_matrix(m.tf[name]))
print("lens in the body", np.round((inv(T_imu_body) @ X)[:3, 3], 3), "looks along", np.round((inv(T_imu_body) @ X)[:3, 2], 3), "IMU in the body", np.round(inv(T_imu_body)[:3, 3], 3))
if any(inject):
    axes = make(inv(T_imu_body)[:3, :3])
    E = axes.T @ make(rot("x", np.radians(inject[0])) @ rot("y", np.radians(inject[1])), [0, 0, inject[2]]) @ axes
    c = make(np.eye(3), X[:3, 3]); X = c @ E @ inv(c) @ X
info = m._yaml(f"{name}_caminfo")["camera_info"]; K = np.array(info["K"], float).reshape(3, 3)
td = m.image_stamps(name)
cfg = g1.core_config(); cfg.lio = make_config(m, []); cfg.imu_delay = 0.0
cfg.T_body_imu = inv(T_imu_body); cfg.sensor_height = 0.95
if name.endswith("lower"): cfg.near.body = ((-0.8, -0.45, -0.9), (0.55, 0.45, 0.3))
front = FrontEnd(cfg); front.T_imu_body = T_imu_body
alone = _core.LocalMap(cfg.local_map)
imu, k = m.imu(), 0
cloud, bad, ms, log, frames, extra = [], [], [], [], 0, 0
first = True; hist = {}
for n, scan in enumerate(m.scans(start, stop)):
    if n == 0: k = max(0, int(np.searchsorted(imu[:, 0], scan.t0)) - 200)
    j = np.searchsorted(imu[:, 0], scan.t_end + 0.012)
    front.on_imu(imu[k:j]); k = j
    i = int(np.searchsorted(td, scan.t_end, "right")) - 1
    if i >= 0 and scan.t_end - td[i] < 0.2:
        z = cv2.imread(str(Path(m.root) / "img" / name / f"{i:06d}.png"), cv2.IMREAD_UNCHANGED)
        t0 = time.perf_counter(); p = _core.depth_points(z, K, 0.001); a = (time.perf_counter() - t0) * 1e3
        front.on_depth(td[i], transform(X, p.astype(np.float64)).astype(np.float32), X[:3, 3])
    else: a = 0
    out, packet = front.on_scan(scan)
    if packet is None: continue
    T = np.asarray(packet.T_odom_imu); pts = transform(T, packet.points); foot = front._foot(T)
    if first: alone.assume_free(foot[0], foot[1], 1.0, foot[2]); first = False; print("ground offset", front._ground_offset)
    alone.update(packet.t, pts, T[:3, 3] + T[:3, :3] @ np.asarray(cfg.lio.T_imu_lidar)[:3, 3], foot)
    near = np.linalg.norm(pts[:, :2] - T[:2, 3], axis=1) < 3.5
    cloud.append(pts[near]); frames += 1
    ms.append((a, out.local.ms_near, out.local.ms_total))
    A, Bm = np.asarray(alone.state), np.asarray(front.local.state)
    ys, xs = np.nonzero((Bm == 2) & (A == 1))
    o = np.asarray(alone.grid_origin); g = np.asarray(front.local.ground)
    occ = front.local.occupied_voxels(); ck = {}
    if len(ys):
        cx, cy = np.floor((occ[:, 0] - o[0]) / .05).astype(int), np.floor((occ[:, 1] - o[1]) / .05).astype(int)
        for y, x in zip(ys, xs):
            h = occ[(cx == x) & (cy == y)]; h = h[(h[:, 2] - np.asarray(alone.ground)[y, x] > .06) & (h[:, 2] - np.asarray(alone.ground)[y, x] < 1.4)]
            hist.setdefault((round((o[0] + x * .05) / .05), round((o[1] + y * .05) / .05)), []).append((n + start, *(np.round([h[:, 2].min() - np.asarray(alone.ground)[y, x], h[:, 2].max() - np.asarray(alone.ground)[y, x], h[:, 3].max()], 3) if len(h) else (0, 0, 0))))
    for y, x in zip(ys, xs): bad.append((n + start, o[0] + (x + .5) * .05, o[1] + (y + .5) * .05, np.asarray(alone.ground)[y, x], T[0, 3], T[1, 3]))
    extra += int(((Bm == 1) & (A != 1)).sum())
    if n % 100 == 99: s = front.near.status(); log.append((n + start, s["state"], np.round(np.degrees(front.near.turn), 2).tolist(), np.round(front.near.shift * 1e3, 1).tolist(), s["rms_mm"], len(front.local.near_index)))
for l in log[:12]: print(*l)
print("frames", frames, "status", front.near.status(), "turn deg", np.round(np.degrees(front.near.turn), 2), "shift mm", np.round(front.near.shift * 1e3, 1))
print("ms: reduce picture, near part, whole map  P50", np.round(np.percentile(ms, 50, 0), 2), "P95", np.round(np.percentile(ms, 95, 0), 2))
bad = np.array(bad).reshape(-1, 6)
print("cells that only the camera calls obstacle, per frame:", round(len(bad) / max(frames, 1), 2), " cells only it calls free:", round(extra / max(frames, 1), 1))
if len(bad):
    from scipy.spatial import cKDTree
    q = np.vstack(cloud); base = np.median(bad[:, 3])                      # what the LiDAR has seen above the floor in the whole piece
    ix = np.floor(q[:, :2] / .05).astype(np.int64); key = (ix[:, 0] + 100000) * 1000000 + ix[:, 1] + 100000
    o = np.argsort(key); kq, zq = key[o], q[o, 2]; u, st, cnt = np.unique(kq, return_index=True, return_counts=True)
    lo = np.minimum.reduceat(zq, st); up = zq > np.repeat(np.maximum(np.minimum(lo, base + .1), base - .1), cnt) + .06; up &= zq < base + 1.3
    n_up = np.add.reduceat(up.astype(int), st); things = u[n_up >= 3]
    T_xy = np.column_stack([things // 1000000 - 100000, things % 1000000 - 100000]) * .05 + .025
    cells, inv_, frames_of = np.unique(np.floor(bad[:, 1:3] / .05).astype(int), axis=0, return_inverse=True, return_counts=True)
    c_xy = cells * .05 + .025; d = cKDTree(T_xy).query(c_xy)[0]
    print("different cells:", len(cells), " distance to something that the LiDAR has seen above the floor: within 7 cm", int((d < .071).sum()), " 15 cm", int(((d >= .071) & (d < .151)).sum()), " farther", int((d >= .151).sum()))
    far = d >= .151
    for c, n_, e in sorted(zip(c_xy[far].tolist(), frames_of[far], d[far]), key=lambda r: -r[1])[:12]:
        f = bad[(np.abs(bad[:, 1] - c[0]) < .03) & (np.abs(bad[:, 2] - c[1]) < .03)]; h = hist.get((round(c[0] / .05 - .5), round(c[1] / .05 - .5)), [])
        print("   far from it:", np.round(c, 2), "frames", n_, "from", int(f[0, 0]), "to", int(f[-1, 0]), "distance", round(e, 2), "height", (float(min(a[1] for a in h)), float(max(a[2] for a in h))) if h else None, "range", np.round(np.hypot(*(f[:, 1:3] - f[:, 4:6]).T).min(), 2))
    np.savez(f"/tmp/claude-0/s/952302915169/scratchpad/near/cells_{name}_{start}.npz", cells=c_xy, frames=frames_of, d=d, bad=bad)
