import sys
import numpy as np
from realtime import _core
from realtime.tests.test_safety_and_planner import Room
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
np.set_printoptions(precision=3, suppress=True, linewidth=200)
nav = LocalNavigator(NavigatorConfig())
for x in map(float, sys.argv[1].split(",")):
    room = Room().box(x, -0.6, x + 0.8, 0.6)
    for name, cfg in (("goto, goal behind the robot", nav.cfg.local), ("away", nav._away)):
        cfg.explain = True
        r = room.plan((0, 0, 0), (-2.0, 0.0), config=cfg)
        t = np.array(r.table); o = np.argsort(t[:, 3])
        print(f"table {x} {name}: admissible {r.admissible}/{r.candidates} best {np.round(r.command, 2)} ttc {r.time_to_collision:.2f}")
        print("    vx vy wz | score goal heading clear miss min_clear"); print("   ", str(t[o[:4]]).replace("\n", "\n    "))
        b = t[o][t[o][:, 0] < 0][:3]; print("    backwards:", str(b).replace("\n", "\n    "))
