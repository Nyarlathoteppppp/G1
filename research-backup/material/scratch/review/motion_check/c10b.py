"""Finding 10, second part: a prediction with weight nan inside the navigator, on open ground, goal 2.5 m ahead."""
import numpy as np
from types import SimpleNamespace
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.navigation.reanchor import StampedPath
from realtime.runtime.messages import Guidance, LocalView
from scipy.ndimage import distance_transform_edt

n, cell, origin = 160, 0.05, np.array([-4., -4.])
state = np.ones((n, n), np.uint8)
esdf = np.full((n, n), 4.0, np.float32)
view = LocalView(0.0, state, np.zeros(state.shape, np.float32), esdf, origin, SimpleNamespace(cell=cell, moving_speed=0.35), [])

def run(make, seconds=40.0):
    nav, q, v, goal = LocalNavigator(NavigatorConfig()), np.array([0., 0., 0.]), np.zeros(3), Goal(1, np.array([2.5, 0.0]), None)
    done = None
    try:
        for k in range(int(10 * seconds)):
            t = 0.1 * k
            R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
            T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
            nav.accept(Guidance(t, np.eye(4), goal, np.array([q[:2], goal.position])))
            out = nav.step(t, view, T, v, 0.15, make(t, T))
            v = v + (out.command - v) * np.array([0.25, 0.25, 0.5])
            q += 0.1 * np.array([*(R @ v[:2]), v[2]])
            if out.mode.value in ("arrived", "failed"):
                done = round(t, 1); break
        return out.mode.value, done, np.round(q, 2).tolist()
    except Exception as e:
        return "raised", f"{type(e).__name__}: {e}", round(t, 1)

line = np.column_stack([np.linspace(0.1, 2.0, 20), np.zeros(20)])
print("no prediction  ", run(lambda t, T: None))
print("good prediction", run(lambda t, T: StampedPath(t - 0.3, line, T, goal_id=1)))
print("confidence nan ", run(lambda t, T: StampedPath(t - 0.3, line, T, goal_id=1, confidence=float("nan"))))
print("empty path     ", run(lambda t, T: StampedPath(t - 0.3, np.zeros((0, 2)), T, goal_id=1)))
print("1e200          ", run(lambda t, T: StampedPath(t - 0.3, line * 1e200, T, goal_id=1)))
