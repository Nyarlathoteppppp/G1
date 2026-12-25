import sys; sys.path.insert(0, "/home/user/G1"); sys.path.insert(0, "/home/user/G1/realtime/tests")
import numpy as np
import test_near_field as T
from realtime.simulation.world import World
stroll = T.stroll.__wrapped__() if hasattr(T.stroll, "__wrapped__") else T.stroll.__pytest_wrapped__.obj()
print("scans", stroll.scans[0].t_end, len(stroll.scans), "first pose", np.round(stroll.truth[0][:3, 3], 3))
for until in (1.9, 3.0):
    for cam in (False, True):
        f = T.follow(stroll, T.off(1.0, 1.0, -0.01), camera=cam, until=until)
        l = f.local
        print(until, cam, "index", f.index, f.near.status(), "pose", np.round(np.asarray(f.last_scan.lio.T_world_imu)[:3, 3], 3), "foot", f._foot(np.asarray(f.last_scan.lio.T_world_imu)))
        for y in (0.0, 0.4):
            print("   y", y, " ".join(f"{x:.2f}:{int(T.at(l.state, l, x, y))}" for x in np.arange(0.025, 1.5, 0.05)))
