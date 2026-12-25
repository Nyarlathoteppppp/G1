"""comeback.py BEFORE DISTANCE SPEED K [SPEC]: what the robot does when somebody who has passed turns round K s later."""
import sys, numpy as np, importlib.util
import realtime.tests.test_people as T
from realtime.benchmarks.encounters import turned
from realtime.navigation import navigator as N
spec = importlib.util.spec_from_file_location("variants", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); sys.modules["variants"] = V; spec.loader.exec_module(V)
before, distance, speed, k = map(float, sys.argv[1:5]); s = sys.argv[5] if len(sys.argv) > 5 else "-"
if s != "-": T.NavigatorConfig = V.make(s)
rows = []; real = N.LocalNavigator.step
def step(self, t, view, pose, vel, age, prediction=None, released=None, free=True):
    out = real(self, t, view, pose, vel, age, prediction, released, free)
    b = distance / speed + k; y = speed * (min(t, b) + turned(t - b)[0]) - distance
    k0 = view.tracks[0]; g = self.gaits._known[k0.id][1]
    rows.append((t, t - distance / speed, y, k0.velocity[1], g[1], pose[0, 3], pose[1, 3], *out.command, out.note)); return out
T.LocalNavigator.step = step
low, q = T.cross(before, distance, speed, turn=k * speed)
for r in rows: print("t %4.1f after %5.1f | he %5.2f v %5.2f gait %5.2f | robot x %5.2f y %5.2f cmd %5.2f %5.2f %5.2f %s" % r)
print("gap", round(low, 3), "end", q.round(2))
