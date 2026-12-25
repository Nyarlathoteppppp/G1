"""New: how long do a `save` request, the copy for the autosave and a join keep the mapping loop from reading scans? (this machine, loaded, one thread)
The ring `odom` holds 24 scans, 2.4 s."""
import sys, os, shutil
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from dataclasses import replace as rep
from realtime.mapping.backend import Keyframe
from realtime.runtime.stored import StoredMap
from realtime.runtime import contract
packets, truth = room_run(); cfg = g1.core_config()
m = MapServer(cfg)
for p in packets: m.on_packet(p)
c = m.color.extract()
def big(nx, ny):
    s = MapServer(cfg)
    for i in range(nx):
        for j in range(ny):
            S = make(None, [18.3 * i, 7.3 * j, 0.0]); n = len(s.backend.keyframes)
            for k in m.backend.keyframes: s.backend.keyframes.append(Keyframe(n + k.id, k.t, k.T_odom_imu, S @ k.T_map_imu, k.cloud, k.travel, 0))
            for q in m.grid.patches.values(): s.grid.patches[n + q.keyframe] = rep(q, keyframe=n + q.keyframe)
            s.color.load(c["xyz"] + S[:3, 3].astype(np.float32), c["rgb"], c["info"], c["hits"], c["views"], c["owner"] + n)
    s.grid.recompose([k.T_map_imu for k in s.backend.keyframes])
    return s
for nx, ny in ((2, 2), (4, 4), (6, 5)):
    s = big(nx, ny); f = os.path.join(HERE, "xd_map"); shutil.rmtree(f, ignore_errors=True)
    t = time.perf_counter(); w = s.storage(f); copy = time.perf_counter() - t; t = time.perf_counter(); w(); write = time.perf_counter() - t
    size = sum(x.stat().st_size for x in __import__("pathlib").Path(f).iterdir()) / 1e6
    run = MapServer(cfg)
    for p in packets[:60]: run.on_packet(p)
    o = StoredMap(s.color, s.backend, s.grid, s.things, s.frame); run.stored = [o]
    t = time.perf_counter(); run.join(o, np.eye(4)); join = time.perf_counter() - t
    print(f"{len(s.color) / 1e6:.2f} M voxels, {len(s.backend.keyframes)} keyframes, {size:.0f} MB: `save` blocks {copy + write:.1f} s (autosave only {copy:.2f} s), join {join:.1f} s -> scans lost by a save: {max(0, round((copy + write - 2.4) * 10))}", flush=True)
shutil.rmtree(os.path.join(HERE, "xd_map"), ignore_errors=True)
