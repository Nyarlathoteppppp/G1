import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib; corelib.use(sys.argv[1])
import numpy as np
from collections import Counter
from realtime.tests.test_safety_and_planner import Room
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from t_turn import clear
nav = LocalNavigator(NavigatorConfig())
room = Room().box(-1.4, 0, 0, 0.8).box(-3, -1.0, 3, -0.84); e = room.esdf()
n, shown = {k: Counter() for k in ("goto", "away")}, 0
for x in np.arange(0.10, 0.32, 0.03):
    for y in np.arange(-0.30, -0.10, 0.03):
        for yaw in np.arange(2.0, 3.2, 0.2):
            p = (x, y, yaw); c0 = clear(room, e, p)
            if not -0.14 < c0 < 0.03: continue
            for name, cfg in (("goto", nav.cfg.local), ("away", nav._away)):
                r = room.plan(p, (-2.5, -0.42), config=cfg)
                end = clear(room, e, np.asarray(r.trajectory)[min(9, len(r.trajectory) - 1)])
                k = "leads away" if end > c0 + 0.02 else "touches" if r.time_to_collision < 0.6 else "stays"
                n[name][k] += 1
                if name == "goto" and k == "touches" and shown < 8:
                    shown += 1; print(f"   ({x:.2f}, {y:.2f}, {yaw:.1f}) clear {c0:.3f} goto {np.round(r.command, 2)} ttc {r.time_to_collision:.2f}")
print({k: dict(v) for k, v in n.items()})
