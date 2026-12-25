"""I: how long one search blocks the mapping loop, as a function of the area of the stored map (4-core x86, one thread, other jobs running)."""
import sys, os, copy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from realtime.mapping.backend import Keyframe
from realtime.runtime.stored import StoredMap
packets, truth = room_run()
cfg = g1.core_config()
m = MapServer(cfg)
for p in packets: m.on_packet(p)
c = m.color.extract()
def big(nx, ny):
    s = MapServer(cfg)
    base = m.backend.keyframes
    patches = dict(m.grid.patches)
    for i in range(nx):
        for j in range(ny):
            S = make(None, [18.3 * i, 7.3 * j, 0.0]); n = len(s.backend.keyframes)
            for k in base:
                s.backend.keyframes.append(Keyframe(n + k.id, k.t, k.T_odom_imu, S @ k.T_map_imu, k.cloud, k.travel, 0))
            for q in patches.values():
                from dataclasses import replace as rep
                s.grid.patches[n + q.keyframe] = rep(q, keyframe=n + q.keyframe)
            s.color.load(c["xyz"] + S[:3, 3].astype(np.float32), c["rgb"], c["info"], c["hits"], c["views"], c["owner"] + n)
    s.grid.recompose([k.T_map_imu for k in s.backend.keyframes])
    return s
run = MapServer(cfg)
for p in packets[:110]: run.on_packet(p)
cloud, T = run.backend.recent_cloud()
for nx, ny in ((1, 1), (3, 4), (6, 8), (10, 14)):
    s = big(nx, ny)
    o = StoredMap(s.color, s.backend, s.grid, s.things, s.frame)
    t = time.perf_counter(); r = o.look(0.0, cloud, T); a = time.perf_counter() - t
    o.forget(); t = time.perf_counter(); o.look(100.0, cloud, T); b = time.perf_counter() - t
    t = time.perf_counter(); s.grid.recompose([k.T_map_imu for k in s.backend.keyframes]); g = time.perf_counter() - t
    print(f"{18.3 * nx:5.0f} x {7.3 * ny:4.0f} m, {len(s.backend.keyframes):4d} keyframes, {len(s.color) / 1e6:.1f} M voxels: first search {a:.2f} s, next {b:.2f} s; recompose {g:.2f} s; bev {s.backend._reference_bev[1].shape}", flush=True)
