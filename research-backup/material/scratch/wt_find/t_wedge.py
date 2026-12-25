"""A robot whose hands are already at a table edge: what does the local planner choose?"""
import numpy as np
from realtime import _core
from realtime.tests.test_safety_and_planner import Room
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
nav = LocalNavigator(NavigatorConfig())
print(_core.__file__)
for x in (0.30, 0.33, 0.36, 0.40, 0.42, 0.44):
    room = Room().box(x, -0.6, x + 0.8, 0.6)
    for name, goal in (("goal behind the table", (2.0, 0.0)), ("goal beside", (0.0, 2.0)), ("goal behind the robot", (-2.0, 0.0))):
        out = []
        for cfg in (nav.cfg.local, nav._away, nav._turn):
            r = room.plan((0, 0, 0), goal, config=cfg, **(dict(goal_distance=0.0, goal_yaw=1.0, speed_limit=0.0) if cfg is nav._turn else {}))
            out.append(f"{np.round(r.command, 2)} ttc {r.time_to_collision:.2f}")
        print(f"table {x:.2f} m ahead, {name}: goto {out[0]} | away {out[1]} | turn {out[2]}")
