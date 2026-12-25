"""How long the mapping loop waits while another thread searches a large stored map. Prints the gaps of a loop that takes in scans at 10 Hz."""
import sys, time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
sys.path.insert(0, "/home/user/G1"); sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/maps_and_frames")
import numpy as np
from realtime.config import g1
from realtime.geometry import make
from realtime.mapping.backend import Keyframe
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import ScanPacket
from realtime.runtime.stored import StoredMap
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

def room():
    w = World(name="room")
    w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
    w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5).box(11.5, 1.0, 0, 12.4, 1.8, 0.8)
    data = walk(w, 16.0, speed=0.7, seed=3)
    front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012); front.on_imu(data.imu[k:j]); k = j
        p = front.on_scan(scan)[1]
        if p is not None: packets.append(p)
    return packets

packets, cfg, S = room(), g1.core_config(), None
m = MapServer(cfg)
for p in packets: m.on_packet(p)
c = m.color.extract()
def big(nx, ny):
    s = MapServer(cfg)
    for i in range(nx):
        for j in range(ny):
            S = make(None, [18.3 * i, 7.3 * j, 0.0]); n = len(s.backend.keyframes)
            for k in m.backend.keyframes: s.backend.keyframes.append(Keyframe(n + k.id, k.t, k.T_odom_imu, S @ k.T_map_imu, k.cloud, k.travel, 0))
            for q in m.grid.patches.values(): s.grid.patches[n + q.keyframe] = replace(q, keyframe=n + q.keyframe)
            s.color.load(c["xyz"] + S[:3, 3].astype(np.float32), c["rgb"], c["info"], c["hits"], c["views"], c["owner"] + n)
    s.grid.recompose([k.T_map_imu for k in s.backend.keyframes])
    return StoredMap(s.color, s.backend, s.grid, s.things, s.frame)
other = World(name="other"); other.floor(-5, -5, 5, 5).wall(-5, -5, 5, -5).wall(5, -5, 5, 5).wall(5, 5, -5, 5).wall(-5, 5, -5, -5).box(1, 2, 0, 2, 3, 1)
for nx, ny in ((3, 4), (6, 8)):
    s = big(nx, ny)
    for threaded in (False, True):
        s.forget(); s.searches = 0; s._check = None; s.backend._reference_bev = None
        run = MapServer(cfg); pool = ThreadPoolExecutor(1)
        if threaded: run.submit = pool.submit
        for p in packets[:20]: run.on_packet(p)
        run.stored = [s]; run.join = lambda s, T: None
        gaps, start, k, last, n = [], time.monotonic(), 20, time.monotonic(), 0
        while time.monotonic() - start < 9.0:
            t = time.monotonic()
            if t - start > 0.1 * n:
                run.on_packet(packets[20 + n % 60]); n += 1
            run.background(t - start + 100.0)
            gaps.append(time.monotonic() - t); time.sleep(0.004)
        lat = run.lat.summary()["stages_ms"]
        print(f"{18.3 * nx:.0f} x {7.3 * ny:.0f} m, {len(s.color) / 1e6:.1f} M voxels, thread {threaded}: longest rounds [s] {np.round(np.sort(gaps)[-4:], 2)}, scans {n}, searches {s.searches}, search ms {lat.get('recognise')}", flush=True)
        pool.shutdown()
