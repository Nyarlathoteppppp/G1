"""D: robot whose mapping process was restarted (map 1 = its autosave) is recognised in the office map (map 2), walks on through unmapped
rooms and comes back into the office. What does the first loop closure do to the place where the maps were joined?"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from realtime.mapping.backend import MapBackend
pts = np.random.default_rng(0).uniform(-3, 3, (300, 3)).astype(np.float32)
def path(b, places, t0=0.0, drift=None):
    for t, p in enumerate(places): b.add_scan(t0 + t, make(None, [*p, 0.0]), pts)
    if b._part_poses: b.close_keyframe(t0 + len(places))
    return b
def case(tied, DR=0.6):
    # office: a corridor of 20 m along x at y = 0 and one of 20 m at y = 30 (its last keyframes); robot's own path 0.4 m beside
    office = path(MapBackend(), [(x, 0.0) for x in np.arange(0, 20, 1.1)] + [(20, y) for y in np.arange(1, 30, 1.1)] + [(x, 30.0) for x in np.arange(20, 0, -1.1)])
    auto = path(MapBackend(), [(x, 0.7) for x in np.arange(0, 6, 1.1)])
    run = path(MapBackend(), [(x, 0.7) for x in np.arange(6.6, 9, 1.1)])
    run.join(auto)                                       # resume(): the newest keyframe does not exist yet in reality; here it ties to the autosave
    path(run, [(x, 0.7) for x in np.arange(6.0, 3.0, -1.1)], 100.0)       # turns round, walks beside its own old path
    n = run.join(office)
    k = run.keyframes[run._newest]
    ties = [e for e in run.edges if max(e[0], e[1]) >= n > min(e[0], e[1])]
    if tied and not ties:
        o = min(run.keyframes[n:], key=lambda o: np.linalg.norm(o.T_map_imu[:3, 3] - k.T_map_imu[:3, 3]))
        run.edges.append((o.id, k.id, inv(o.T_map_imu) @ k.T_map_imu, 0.01, 0.05, False))
    join_place = k.id
    # 30 m through rooms that no map knows; the odometry drifts by 0.6 m on the way
    way = [(-1.1 * i, 0.7 + i * 30 / 27) for i in range(1, 28)]
    drifted = [(x + DR * i / len(way), y) for i, (x, y) in enumerate(way, 1)]
    before_n = len(run.keyframes)
    path(run, drifted, 200.0)
    last = run.keyframes[run._newest]
    true_last = make(None, [*way[-1], 0.0])
    o = min(run.keyframes[n:before_n], key=lambda o: np.linalg.norm(o.T_map_imu[:3, 3] - true_last[:3, 3]))
    run.edges.append((o.id, last.id, inv(o.T_map_imu) @ true_last, run.cfg.loop_sigma_rot, run.cfg.loop_sigma_pos, True))
    old = [q.T_map_imu.copy() for q in run.keyframes]
    c = run.optimize()
    move = [float(np.linalg.norm(q.T_map_imu[:3, 3] - b[:3, 3])) for q, b in zip(run.keyframes, old)]
    print(f"{'tied to both maps' if tied else 'as the program joins':22s} edges to the office map at the join: {len(ties) + (tied and not ties)};",
          "no correction" if c is None else f"robot corrected by {move[last.id]:.2f} m; the place of the join (matched there to a few cm) moves by {move[join_place]:.2f} m, the autosaved map by {max(move[3:3 + len(auto.keyframes)]):.2f} m, office {max(move[n:before_n]):.2f} m")
for d in (0.6, 0.3, 0.15):
    print("drift", d, "m on 30 m"); case(False, d); case(True, d)
