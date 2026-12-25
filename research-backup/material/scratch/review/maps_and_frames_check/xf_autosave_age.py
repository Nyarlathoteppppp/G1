"""New: the autosave is older than the last loop closure. `resume` puts the robot into the old geometry with the new T_map_odom."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run(); cfg = g1.core_config(); f = os.path.join(HERE, "xf_live")
def drifted(ps, total, n):
    out = []
    for k, p in enumerate(ps):
        q = ScanPacket.read(p.buffer()); y = total * min(1.0, max(0.0, (k - 10) / (n - 10)))
        D = make(None, [0.0, y, 0.0]); q.T_odom_imu = D @ p.T_odom_imu
        q.trajectory = p.trajectory.copy()
        out.append(q)
    return out
for total in (0.6, 0.9, 1.3):
    ps = drifted(packets, total, 100)
    m = MapServer(cfg)
    for p in ps[:100]: m.on_packet(p)
    m.save(f)                                                                   # the autosave
    b = m.backend; a, z = b.keyframes[0], b.keyframes[-1]
    true = inv(truth[round(a.t, 3)]) @ truth[round(z.t, 3)]
    b.edges.append((a.id, z.id, true, b.cfg.loop_sigma_rot, b.cfg.loop_sigma_pos, True)); c = b.optimize()          # loop closure
    if c is not None: m.on_corrections(c)
    left = Guidance.read(m.guidance(1.0).buffer())
    s = MapServer.load(cfg, f); s.resume(left, 1.0)                              # mapping process dies and starts again
    for k, p in enumerate(ps[100:]): s.on_packet(p); s.background(1000 + p.t)
    b = s.backend; own = [k for k in b.keyframes if k.session == b.session]; old = [k for k in b.keyframes if k.session != b.session]
    def error(k, o):                                                           # relative pose in the map against the truth
        d = inv(inv(truth[round(o.t, 3)]) @ truth[round(k.t, 3)]) @ inv(o.T_map_imu) @ k.T_map_imu
        return float(np.linalg.norm(d[:3, 3]))
    loops = [e for e in b.edges if e[5]]
    print(f"correction {total:.2f} m: robot against the nearest keyframe of the resumed map: {error(own[0], old[-1]):.3f} m off at the first keyframe, {error(own[-1], old[-1]):.3f} m at the end; own keyframes {len(own)}, loop edges found {len(loops)}")
