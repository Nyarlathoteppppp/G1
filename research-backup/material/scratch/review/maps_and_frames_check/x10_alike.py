"""Finding 10: how far has the robot moved between the two agreeing searches, and does the second one contain anything new?"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
import realtime.runtime.stored as stored
cfg = g1.core_config()
mapped, _ = cached("k_mapped", None); same, _ = cached("k_same", None)
m = feed(MapServer(cfg), mapped); m.save(os.path.join(HERE, "x10_room"))
s = MapServer.load(cfg, os.path.join(HERE, "x10_room")); o = s.stored[0]
real = o.backend.relocalize
def spy(cloud, T, **kw):
    r = real(cloud, T, **kw)
    print(f"   search at scan {k}: robot is {np.linalg.norm(T[:2, 3] - T0[:2, 3]):.2f} m from the start, ok={r.ok}, fit {r.inlier_ratio:.2f}, runner-up {r.runner_up:.2f}, common {0 if r.place is None else r.place.common:.1f} m, contradiction {0 if r.place is None else r.place.conflict:.2f} m")
    return r
o.backend.relocalize = spy
T0 = same[0].T_odom_imu
for k, p in enumerate(same):
    s.on_packet(p); s.background(1000.0 + p.t)
    if s.joined: print(f"   JOINED at {p.t - same[0].t:.1f} s; keyframes of its own so far: {len([q for q in s.backend.keyframes if q.session == s.backend.session])} (closed by the join)"); break
