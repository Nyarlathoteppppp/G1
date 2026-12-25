"""New: join while the newest scan is not trusted. The keyframe closed by `join` has the pose of the last trusted scan, its grid patch the local map of the newest one."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run(); r2, truth2 = cached("room_r2", None); cfg = g1.core_config()
m = feed(MapServer(cfg), packets); f = os.path.join(HERE, "xc_office"); m.save(f)
for n in (0, 3, 6):
    s = MapServer.load(cfg, f); ps = shifted(r2, 3.0, np.eye(4), 100.0)[:90]
    for k, p in enumerate(ps):
        p.trusted = k < len(ps) - n
        s.on_packet(p)
    before = len(s.backend.keyframes); seen = {}
    real = s.grid.make_patch
    def spy(i, local, T): seen["T"] = T.copy(); return real(i, local, T)
    s.grid.make_patch = spy
    s.join(s.stored[0], np.eye(4))
    k = s.backend.keyframes[before]
    print(f"{n} scans without trust before the join: the patch is placed {np.linalg.norm((inv(k.T_odom_imu) @ seen['T'])[:2, 3]):.3f} m beside the place where it was seen")
