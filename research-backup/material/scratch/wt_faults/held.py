"""A robot that is not allowed to move, with a free way to the goal: what does the local navigator make of the time?"""
import numpy as np
from types import SimpleNamespace
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Guidance, LocalView
from realtime.tests.test_safety_and_planner import Room

room = Room()
nav, goal = LocalNavigator(NavigatorConfig()), Goal(1, np.zeros(2), None)
view = LocalView(0.0, room.state, np.zeros(room.state.shape, np.float32), room.esdf(), room.origin, SimpleNamespace(cell=room.cell, moving_speed=0.35), [])
q = np.array([-2.0, 0.0, 0.0])
T = np.eye(4); T[:2, 3] = q[:2]
last = None
for k in range(900):
    t = 0.1 * k
    nav.accept(Guidance(t, np.eye(4), goal, np.array([q[:2], [0.0, 0.0]])))
    out = nav.step(t, view, T, np.zeros(3), 0.15, None, np.zeros(3))
    if (out.mode.value, out.note) != last:
        last = (out.mode.value, out.note)
        print(f"{t:5.1f} s  {last}  recoveries {nav._recoveries}  command {np.round(out.command, 2)}")
