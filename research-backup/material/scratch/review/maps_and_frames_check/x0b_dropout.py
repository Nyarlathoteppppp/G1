"""Finding 0 without any crash: --map office, not recognised yet, odometry restarts (dropout > 2 s): two stored maps wait, the turn decides which is recognised last."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run(); r1, truth1 = cached("room_r1", None); r2, truth2 = cached("room_r2", None)
cfg = g1.core_config(); f = os.path.join(HERE, "x0b_office")
A = feed(MapServer(cfg), packets); A.save(f)
W_O = truth[round(packets[-1].t, 3)] @ inv(packets[-1].T_odom_imu) @ inv(A.backend.T_map_odom)
W_2 = truth2[round(r2[-1].t, 3)] @ inv(r2[-1].T_odom_imu)
for turn in (0, 1):
    s = MapServer.load(cfg, f)
    for p in r1: s.on_packet(p)                         # not recognised so far
    s._turn = turn; log = []
    for k, p in enumerate(shifted(r2, 3.0, np.eye(4), 100.0)):
        s.on_packet(p); n = len(s.stored); s.background(1000 + p.t)
        if len(s.stored) < n: log.append((round(p.t - 100.0, 1), "office" if s.frame == A.frame else "the first minutes of today"))
    g = np.array([[2.0, 0.5, 0.0]])
    off = np.linalg.norm((transform(W_2 @ inv(s.backend.T_map_odom), g) - transform(W_O, g))[0, :2])
    print(f"turn {turn}: frames after the joins: {log}; localised {s.joined}; frame at the end is office: {s.frame == A.frame}; `goto 2.0 0.5` leads {off:.2f} m away")
