"""What is left of finding 11 when the owners are clamped: distance of the old places to the nearest voxel right after the join and after the correction."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from scipy.spatial import cKDTree
packets, truth = room_run(); r2, truth2 = cached("room_r2", None); cfg = g1.core_config()
for cut in (45, 100, 141):
    m = MapServer(cfg)
    for p in packets[:cut]: m.on_packet(p)
    K = len(m.backend.keyframes); m.new_session(); old = m.stored[0]
    for p in shifted(r2, 2.0, np.eye(4), 100.0)[:60]: m.on_packet(p)
    W1 = truth[round(packets[cut - 1].t, 3)] @ inv(packets[cut - 1].T_odom_imu); W2 = truth2[round(r2[59].t, 3)] @ inv(r2[59].T_odom_imu)
    c = old.color.extract(); xyz = c["xyz"][c["owner"] == K].copy()
    m.join(old, inv(W1) @ W2); b = m.backend
    T = make(rot("z", 0.01), [0.08, 0.02, 0.0]); far = lambda: float((cKDTree(m.color.extract()["xyz"]).query(xyz)[0] > 0.02).mean())
    a = far(); m.color.reanchor([T if k.session == b.session else np.eye(4) for k in b.keyframes] + [T])
    print(f"cut {cut}: old places without a voxel within 2 cm: right after the join {a:.0%}, after the correction of the robot {far():.0%}; frame kept {m.frame == old.frame}")
