"""LocalNavigator called directly: the robot does not move although the planner tells it to. Every PERIOD seconds the gate holds it for 0.5 s.
    wt_run.sh WORKTREE hold_resets.py"""
import numpy as np
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance
from realtime.tests.test_safety_and_planner import Room

for period in (0.0, 4.0, 5.0, 6.0, 7.0):
    nav, view, T, first = LocalNavigator(NavigatorConfig()), Room().view(), np.eye(4), {}
    T[0, 3] = -2.0
    for t in np.arange(0.0, 120.0, 0.1):
        nav.accept(Guidance(t, np.eye(4), Goal(1, np.zeros(2)), np.array([[-2.0, 0.0], [0.0, 0.0]])))
        out = nav.step(t, view, T, np.zeros(3), 0.15, free=not (period and t % period < 0.5))
        first.setdefault(out.mode.value, round(float(t), 1))
    print(f"held every {period:.0f} s: first recovery {first.get('recovery')}, failed {first.get('failed')}, recoveries {nav._recoveries}, command at the end {np.round(out.command, 2)}")
