import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
for n in ("room", "room_r1", "room_r2"):
    ps, tr = cached(n, None)
    print(n, "packets", len(ps), "session", {p.session for p in ps}, "t", round(ps[0].t, 1), round(ps[-1].t, 1), "trusted", sum(p.trusted for p in ps), "way", [round(float(v), 2) for v in (ps[-1].T_odom_imu[:3, 3] - ps[0].T_odom_imu[:3, 3])])
