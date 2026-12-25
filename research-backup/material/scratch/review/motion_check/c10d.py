"""Finding 10, third part: what the navigator does with 1e200 points and with a path through a wall when the robot's own cell is occupied.
Finding 11: LiveRobot.result with a stub."""
import warnings; warnings.filterwarnings("ignore")
import numpy as np
from types import SimpleNamespace
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.navigation.reanchor import StampedPath
from realtime.runtime.messages import Guidance, LocalView
from scipy.ndimage import distance_transform_edt

n, cell, origin = 160, 0.05, np.array([-4., -4.])
def grid(*boxes):
    s = np.ones((n, n), np.uint8)
    for x0, y0, x1, y1 in boxes:
        i0, j0 = np.floor((np.array([x0, y0]) - origin) / cell + 1e-6).astype(int); i1, j1 = np.ceil((np.array([x1, y1]) - origin) / cell - 1e-6).astype(int)
        s[max(j0,0):j1, max(i0,0):i1] = 2
    e = (distance_transform_edt(s < 2) * cell).astype(np.float32) if (s == 2).any() else np.full(s.shape, 4.0, np.float32)
    return LocalView(0.0, s, np.zeros(s.shape, np.float32), e, origin, SimpleNamespace(cell=cell, moving_speed=0.35), [])

def run(view, line, seconds=20.0, conf=1.0):
    nav, q, v, goal = LocalNavigator(NavigatorConfig()), np.array([0.025, 0.025, 0.]), np.zeros(3), Goal(1, np.array([2.5, 0.0]), None)
    reasons, xmax, cmax, cross = {}, 0.0, 0.0, None
    for k in range(int(10 * seconds)):
        t = 0.1 * k
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(t, np.eye(4), goal, np.array([q[:2], goal.position])))
        out = nav.step(t, view, T, v, 0.15, None if line is None else StampedPath(t - 0.3, line, T, goal_id=1, confidence=conf))
        key = (out.mode.value, None if out.prior is None else out.prior.reason, None if out.prior is None else round(out.prior.weight, 2), out.note)
        reasons[key] = reasons.get(key, 0) + 1
        v = v + (out.command - v) * np.array([0.25, 0.25, 0.5]); q += 0.1 * np.array([*(R @ v[:2]), v[2]])
        cross = float(round(q[1], 2)) if cross is None and q[0] > 0.3 else cross
        xmax, cmax = max(xmax, q[0]), max(cmax, float(np.abs(out.command).max()))
        if out.mode.value in ("arrived", "failed"): break
    return {"mode": out.mode.value, "t": round(t, 1), "y_when_crossing_x=0.3": cross, "largest_command": round(cmax, 2), "prior": reasons}

line = np.column_stack([np.linspace(0.1, 2.0, 20), np.zeros(20)])
print("1e200 in the navigator      ", run(grid(), line * 1e200))
wall = (0.3, -3, 0.35, 3)
print("own cell free, wall, path   ", run(grid(wall), line))
print("own cell occupied+wall+path ", run(grid(wall, (0.0, 0.0, 0.05, 0.05)), line))
print("own cell occupied+wall      ", run(grid(wall, (0.0, 0.0, 0.05, 0.05)), None))

