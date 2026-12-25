"""Finding 9: the robot may not move (not armed / hold), and the counters of a restarted control process."""
import warnings; warnings.filterwarnings("ignore")
from types import SimpleNamespace
import numpy as np
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig, GlobalPlanner
from realtime.runtime.messages import Guidance, LocalView, Report
n, cell, origin = 160, 0.05, np.array([-4., -4.])
view = LocalView(0.0, np.ones((n, n), np.uint8), np.zeros((n, n), np.float32), np.full((n, n), 4.0, np.float32), origin, SimpleNamespace(cell=cell, moving_speed=0.35), [])

def run(goal, may_move, seconds=150.0, route=((0., 0.), (2.5, 0.))):
    nav, q, v, rel, log, last = LocalNavigator(NavigatorConfig()), np.zeros(3), np.zeros(3), np.zeros(3), [], None
    for k in range(int(10 * seconds)):
        t = 0.1 * k
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]]); T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(t, np.eye(4), goal, np.array(route)))
        out = nav.step(t, view, T, v, 0.15, None, rel)
        rel = out.command if may_move(t) else np.zeros(3)
        v = v + (rel - v) * np.array([0.25, 0.25, 0.5]); q = q + 0.1 * np.array([*(R @ v[:2]), v[2]])
        if (out.mode.value, nav.give_up) != last: last = (out.mode.value, nav.give_up); log.append((round(t, 1), *last))
        if out.mode.value in ("arrived", "failed"): break
    return out.mode.value, round(t, 1), np.round(q, 2).tolist(), log

r = run(Goal(1, np.array([2.5, 0.0]), None), lambda t: False); print("never armed, free floor, goal 2.5 m ahead:", r[:3]); print("   ", r[3][:16])
r = run(Goal(1, np.array([2.5, 0.0]), None), lambda t: t > 45.0); print("armed 45 s after the order:", r[:3])
r = run(Goal(1, np.array([2.5, 0.0]), None), lambda t: t > 60.0); print("armed 60 s after the order:", r[:3])
r = run(Goal(1, None, None), lambda t: False, 200.0); print("explore, never armed: give_up counter over time", [x for x in r[3] if x[1] != "waiting"][-6:], r[:2])

# second way: counters. The planner remembers (6, 1) of the old control process; the new one reports zeros.
import inspect
src = inspect.getsource(GlobalPlanner.update); i = src.index("_seen"); print("---\n" + src[max(0, i - 700):i + 500])
