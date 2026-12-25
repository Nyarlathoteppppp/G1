"""Small checks: restart delay of a child, a new goal under an old number, nan yaw seen by the whole control half."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
import time
from types import SimpleNamespace
import numpy as np
from realtime.runtime.app import Child
print("--- restart delay: a process that crashes once per hour")
c, now, out = Child("x", ["realtime.no_such_module"]), 0.0, []
import contextlib, os, subprocess
real = subprocess.Popen
import realtime.runtime.app as app
app.subprocess.Popen = lambda *a, **k: real(*a, **{**k, "stderr": subprocess.DEVNULL})
c.start()
for k in range(7):
    c.process.wait(); now += 3600.0
    c.check(now); out.append(round(c._due - now, 1))
    c.check(c._due + 0.01)
print("  waits before the restarts [s]:", out)

print("--- a new goal with the number of the goal that the control half has finished")
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Guidance, LocalView
n, cell, origin = 160, 0.05, np.array([-4., -4.])
view = LocalView(0.0, np.ones((n, n), np.uint8), np.zeros((n, n), np.float32), np.full((n, n), 4.0, np.float32), origin, SimpleNamespace(cell=cell, moving_speed=0.35), [])
def drive(nav, q, goal, t0, seconds):
    v = np.zeros(3)
    for k in range(int(10 * seconds)):
        t = t0 + 0.1 * k; R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]]); T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(t, np.eye(4), goal, np.array([q[:2], goal.position])))
        out = nav.step(t, view, T, v, 0.15); v = v + (out.command - v) * np.array([0.25, 0.25, 0.5]); q += 0.1 * np.array([*(R @ v[:2]), v[2]])
        if k > 3 and out.mode.value in ("arrived", "failed"): break
    return out.mode.value, np.round(q[:2], 2).tolist()
nav, q = LocalNavigator(NavigatorConfig()), np.zeros(3)
print("  goal 1 at (1, 0):", drive(nav, q, Goal(1, np.array([1.0, 0.0]), None), 0.0, 20))
print("  another goal 1 at (3, 0), no guidance without a goal in between:", drive(nav, q, Goal(1, np.array([3.0, 0.0]), None), 30.0, 20))
print("  goal 2 at (3, 0):", drive(nav, q, Goal(2, np.array([3.0, 0.0]), None), 60.0, 20))
