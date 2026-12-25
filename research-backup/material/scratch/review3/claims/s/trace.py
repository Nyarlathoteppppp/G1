"""trace.py TURN DISTANCE SPEED K: timeline of one case of the grid"""
import sys, numpy as np
import realtime.tests.test_people as T
from realtime.benchmarks import encounters as E
turn, d, v, k = map(float, sys.argv[1:5]); E.TURN = turn
rows = []; real = T.LocalNavigator.step
def step(self, t, view, pose, vel, age, prediction=None, released=None, free=True):
    out = real(self, t, view, pose, vel, age, prediction, released, free); b = d / v + k
    y = v * (min(t, b) + E.turned(t - b)[0]) - d; g = self.gaits._known[1]
    rows.append((t - d / v, y, view.tracks[0].velocity[1], g[1][1], pose[0, 3], pose[1, 3], vel[0], vel[1], *out.command)); return out
T.LocalNavigator.step = step
low, q = T.cross(0.8, d, v, turn=k * v)
for r in rows[::2]: print("%5.1f s after he passed | he is at %5.2f, tracker says %5.2f m/s (gait %5.2f) | robot x %5.2f y %5.2f v %5.2f %5.2f | command %5.2f %5.2f %5.2f" % r)
print("smallest gap", round(low, 3), "robot in the end", q.round(2))
