"""Whole decision (`StoredMap.look`) for a standing robot in the symmetric hall with two people beside it, old and new rule."""
import sys, numpy as np
from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.mapping.consistency import Consistency
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.stored import StoredMap
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

new_rule = Consistency.ok_beside
for seconds in (5.0, 6.0, 7.0, 8.0):
    w = World(name="hall")
    w.floor(-2, -5, 12, 5).wall(-2, -5, 12, -5).wall(-2, 5, 12, 5).wall(-2, -5, -2, 5).wall(12, -5, 12, 5)
    for x, y in ((3.0, 3.2), (3.0, -3.2), (7.0, 3.2), (7.0, -3.2)):
        w.cylinder(x, y, 0, 0.25, 2.7)
    d, f, m, k = walk(w, seconds, speed=0.7, seed=1, stand=2.0), FrontEnd(g1.core_config(), session=1.0), MapServer(g1.core_config()), 0
    for s in d.scans:
        j = np.searchsorted(d.imu[:, 0], s.t_end + 0.012); f.on_imu(d.imu[k:j]); k = j
        p = f.on_scan(s)[1]
        if p is not None:
            m.on_packet(p); m.background(p.t)
    m._add_patch(m.backend.close_keyframe(m.packet.t))
    kf = m.backend.keyframes[-1]
    a, z = (x.ravel() for x in np.meshgrid(np.linspace(-1.5, 1.5, 30), np.arange(0.05, 1.7, 0.1)))
    side = np.column_stack([0.22 * np.cos(a) - 0.9, 0.22 * np.sin(a), m.packet.ground_offset + z])
    for people in (0, 1, 2):
        cloud = np.concatenate([kf.points()] + [transform(inv(kf.T_map_imu), side @ rot("z", t).T + kf.T_map_imu[:3, 3]) for t in (0.0, 1.2)[:people]]).astype(np.float32)
        for name, rule in (("old", lambda self, o: False), ("new", new_rule)):
            Consistency.ok_beside = rule
            sm, D, rng = StoredMap(m.color, m.backend, m.grid, m.things, "f"), make(rot("z", 1.0), [3, 2, 0]), np.random.default_rng(0)
            out = []
            for t in range(0, 60, 1):
                T = sm.look(float(t), cloud[rng.random(len(cloud)) < 0.8], D @ kf.T_odom_imu)
                if T is not None:
                    e = np.linalg.norm((T @ D @ kf.T_odom_imu)[:2, 3] - kf.T_map_imu[:2, 3]); out.append(f"joined at {t} s, {e:.2f} m off, common {sm.evidence[-1][1].common:.1f}"); break
            print(f"walk {seconds:.0f} s, {people} people, {name}: {out or 'not recognised'}  searches {sm.searches}", flush=True)
