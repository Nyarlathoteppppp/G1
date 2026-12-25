import time, numpy as np
from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, make, rot
from realtime.mapping.consistency import ConsistencyCheck
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

t0 = time.perf_counter()
w = World(name="hall")
w.floor(-2, -5, 12, 5).wall(-2, -5, 12, -5).wall(-2, 5, 12, 5).wall(-2, -5, -2, 5).wall(12, -5, 12, 5)
for x, y in ((3.0, 3.2), (3.0, -3.2), (7.0, 3.2), (7.0, -3.2)):
    w.cylinder(x, y, 0, 0.25, 2.7)
d = walk(w, 5.0, speed=0.7, seed=1, stand=2.0)
print("walk", round(time.perf_counter() - t0, 1))
f, m, k = FrontEnd(g1.core_config(), session=1.0), MapServer(g1.core_config()), 0
for s in d.scans:
    j = np.searchsorted(d.imu[:, 0], s.t_end + 0.012); f.on_imu(d.imu[k:j]); k = j
    p = f.on_scan(s)[1]
    if p is not None:
        m.on_packet(p); m.background(p.t)
m._add_patch(m.backend.close_keyframe(m.packet.t))
m.grid.compose() if hasattr(m.grid, "compose") else None
print("map", round(time.perf_counter() - t0, 1), len(m.backend.keyframes))
kf = m.backend.keyframes[-1]
cloud, T = kf.points(), make(rot("z", 1.0), [3, 2, 0]) @ kf.T_odom_imu
print("robot in the map", kf.T_map_imu[:3, 3].round(2))
check = ConsistencyCheck(m.grid, m.color)
a = np.linspace(0, 2 * np.pi, 60)
for name, someone in (("nobody", None), ("somebody", 0.8), ("somebody 1.2", 1.2)):
    c = cloud
    if someone:
        z = np.arange(0.05, 1.7, 0.1)
        body = np.array([[-someone + 0.22 * np.cos(x), 0.22 * np.sin(x), h] for x in a for h in z])    # behind the robot, in a level frame at its feet
        P = np.eye(4); P[:3, 3] = [kf.T_map_imu[0, 3], kf.T_map_imu[1, 3], m.packet.ground_offset + kf.T_map_imu[2, 3]]
        body = body + P[:3, 3]
        c = np.concatenate([cloud, (body - kf.T_map_imu[:3, 3]) @ kf.T_map_imu[:3, :3]]).astype(np.float32)
    t = time.perf_counter()
    old = ConsistencyCheck.__call__
    seen = []
    def spy(self, T, cl, g):
        k = old(self, T, cl, g); seen.append((T[:2, 3].round(2).tolist(), round(k.common, 1), round(k.new, 2), round(k.missing, 2), k.ok)); return k
    ConsistencyCheck.__call__ = spy
    r = m.backend.relocalize(c, T, check=check)
    ConsistencyCheck.__call__ = old
    print(name, "ok", r.ok, "at", r.T_map_imu[:2, 3].round(2), "inlier", round(r.inlier_ratio, 3), "runner-up", round(r.runner_up, 3), "refused", r.refused, round(time.perf_counter() - t, 2), "s", seen)
