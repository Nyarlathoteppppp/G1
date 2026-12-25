"""L: learned trajectories with odd inputs, first alone, then in the local navigator."""
import sys, warnings
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
import exp_i as e
from realtime.navigation.reanchor import StampedPath, reanchor
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Guidance, LocalView
warnings.simplefilter("ignore")
far = lambda p: np.full(len(p), 3.0)
line = np.column_stack([np.linspace(0.1, 1.5, 15), np.zeros(15)])
I = np.eye(4)
def show(name, make, now=10.5, q=np.zeros(3), clear=far, goal=0):
    try:
        r = reanchor(make(), now, q, goal, clear)
        print(f"{name:42s} {r.reason:10s} weight {r.weight:.3f} path {None if r.path is None else (len(r.path), np.round(r.path[-1], 2).tolist())}")
    except Exception as x: print(f"{name:42s} raises {type(x).__name__}: {x}")
show("good", lambda: StampedPath(10.0, line, I))
show("no points", lambda: StampedPath(10.0, np.zeros((0, 2)), I))
show("one point", lambda: StampedPath(10.0, line[-1:], I))
show("all points the same", lambda: StampedPath(10.0, np.tile([[1.0, 0.0]], (15, 1)), I))
show("confidence nan", lambda: StampedPath(10.0, line, I, confidence=float("nan")))
show("confidence inf", lambda: StampedPath(10.0, line, I, confidence=float("inf")))
show("confidence -1", lambda: StampedPath(10.0, line, I, confidence=-1.0))
show("confidence 100", lambda: StampedPath(10.0, line, I, confidence=100.0))
show("time nan", lambda: StampedPath(float("nan"), line, I))
show("time 0.05 s ahead", lambda: StampedPath(10.55, line, I))
show("age 1.6", lambda: StampedPath(8.9, line, I))
show("points 1e30", lambda: StampedPath(10.0, line * 1e30, I))
show("points 1e200", lambda: StampedPath(10.0, line * 1e200, I))
show("a wall across the path at 0.3 m, robot free", lambda: StampedPath(10.0, line, I), clear=lambda p: np.abs(p[:, 0] - 0.3))
show("robot centre in an occupied cell, wall at 0.3 m", lambda: StampedPath(10.0, line, I), clear=lambda p: np.where(np.abs(p[:, 0]) < 0.03, 0.0, np.where(np.abs(p[:, 0] - 0.3) < 0.1, 0.0, 1.0)))
nav = LocalNavigator(NavigatorConfig())
goal = Goal(1, np.array([2.5, 0.0]))
view = LocalView(0.0, np.ones((e.N, e.N), np.uint8), np.zeros((e.N, e.N), np.float32), np.full((e.N, e.N), 3.0, np.float32), e.ORIGIN, SimpleNamespace(cell=e.CELL, moving_speed=0.35), [])
for name, conf, pts in (("good", 1.0, line), ("nan", float("nan"), line), ("empty", 1.0, np.zeros((0, 2)))):
    nav = LocalNavigator(NavigatorConfig())
    log = []
    for k in range(700):
        t = 10 + 0.1 * k
        nav.accept(Guidance(t, I, goal, np.array([[0.0, 0.0], [2.5, 0.0]])))
        try: o = nav.step(t, view, I, np.zeros(3), 0.15, StampedPath(t - 0.5, pts, I, goal_id=1, confidence=conf))
        except Exception as x: log.append(f"plan thread dies: {type(x).__name__}: {x}"); break
        log.append((o.mode.value, np.round(o.command, 2).tolist()))
        if o.mode.value == "failed": break
    print(name, "first", log[0], "... last", log[-1], "after", round(0.1 * len(log), 1), "s")
