import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib; corelib.use(sys.argv[1])
import numpy as np
from realtime.tests.test_safety_and_planner import Room
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
nav = LocalNavigator(NavigatorConfig())
room = Room().box(-1.4, 0, 0, 0.8).box(-3, -1.0, 3, -0.84)        # table and wall of the recorded place
for pose in ((0.21, -0.23, 2.56), (0.22, -0.21, 2.56), (0.26, -0.21, 2.45), (0.3, -0.24, 2.4), (0.25, -0.25, 2.3)):
    out = []
    for name, cfg in (("goto", nav.cfg.local), ("away", nav._away)):
        r = room.plan(pose, (-2.5, -0.42), config=cfg)
        out.append(f"{name} {np.round(r.command, 2)} ttc {r.time_to_collision:.2f} clear {r.clearance:.2f}")
    print(pose, " | ".join(out))
