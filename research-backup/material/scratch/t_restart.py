import sys; sys.path.insert(0, '/home/user/G1')
import numpy as np, time
from realtime.config import g1
from realtime.geometry import inv, rotation_angle
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World
w = World(name="room")
w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5).box(11.5, 1.0, 0, 12.4, 1.8, 0.8)
data = walk(w, 30.0, speed=0.35, seed=3)
print(len(data.scans), data.truth[0][:3,3], data.truth[-1][:3,3])
front, m, k = FrontEnd(g1.core_config(), session=1.0), MapServer(g1.core_config()), 0
a = data.scans[0].t0 + 14; b = a + 3.0
E0 = None
for scan, T in zip(data.scans, data.truth):
    if a < scan.t_end < b: continue
    j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
    rows = data.imu[k:j]; k = j
    front.on_imu(rows[(rows[:,0] < a) | (rows[:,0] > b)])
    s = front.session
    p = front.on_scan(scan)[1]
    if front.session != s: print('restart', scan.t_end - data.scans[0].t0, s, front.session)
    if p is not None:
        m.on_packet(p); loc = m.backend.localised
        m.background(scan.t_end)
        if m.backend.localised != loc: print('localised', scan.t_end - data.scans[0].t0)
        D = m.backend.T_map_odom @ p.T_odom_imu @ inv(T)
        if E0 is None: E0 = D; print('first packet', scan.t_end - data.scans[0].t0)
        e = D @ inv(E0)
        if p.index % 20 == 0: print(round(scan.t_end - data.scans[0].t0, 2), p.session, m.backend.localised, np.round(e[:3,3],3), round(rotation_angle(e[:3,:3]),4))
print(dict(front.lat.counts) if hasattr(front.lat,'counts') else '', dict(m.lat.counts) if hasattr(m.lat,'counts') else '')
