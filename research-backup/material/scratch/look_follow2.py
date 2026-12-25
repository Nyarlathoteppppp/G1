import sys; sys.path.insert(0, "/home/user/G1")
import numpy as np
from realtime.navigation.navigator import Goal, Guidance, LocalNavigator, NavigatorConfig
from realtime.navigation.reanchor import StampedPath
from realtime.tests.test_safety_and_planner import Room
def walk(follow, prediction, room, y=0.0):
    c = NavigatorConfig(); c.follow_model = follow
    nav = LocalNavigator(c)
    nav.accept(Guidance(10.0, np.eye(4), Goal(1, np.array([2.8, 0.0])), np.column_stack([np.linspace(0, 2.8, 29), np.zeros(29)])))
    return nav.step(10.0, room.view(), np.eye(4), np.array([0.3, 0.0, 0.0]), 0.1, prediction)
x = np.linspace(0.25, 2.5, 10)
for box in ((0.9, -0.2, 1.2, 0.2), (1.2, -0.3, 1.5, 0.3), (1.4, -0.2, 1.6, 0.2), (0.8, -0.1, 1.0, 0.1), None):
    room = Room().box(*box) if box else Room()
    for side in (1, -1):
        way = StampedPath(9.6, np.column_stack([x, side * 0.75 * np.sin(np.clip(x / 2.4, 0, 1) * np.pi)]), np.eye(4), goal_id=1)
        for f in (0.0, 0.6):
            o = walk(f, way, room)
            print(box, side, f, o.mode.value, o.note, o.command.round(3), o.prior and (o.prior.reason, round(o.prior.weight, 3)))
