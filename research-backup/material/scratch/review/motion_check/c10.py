"""Finding 10: odd model outputs. Finding 11: success of a search in the wall-clock simulation."""
import numpy as np
from types import SimpleNamespace
from realtime import _core
from realtime.navigation.reanchor import StampedPath, reanchor, ReanchorConfig

far = lambda p: np.full(len(p), 9.0)
line = np.column_stack([np.linspace(0.1, 2.0, 20), np.zeros(20)])

def show(name, f):
    try:
        r = f()
        print(f"{name:34s} reason={r.reason!r} weight={r.weight!r} path={None if r.path is None else (len(r.path), np.round(r.path[-1],2).tolist())}")
    except Exception as e:
        print(f"{name:34s} raised {type(e).__name__}: {e}")

import inspect
print(inspect.signature(StampedPath))
print(inspect.getsource(reanchor))
I = np.eye(4)
show("good", lambda: reanchor(StampedPath(10., line, I), 10.5, np.zeros(3), 0, far))
show("confidence nan", lambda: reanchor(StampedPath(10., line, I, confidence=float('nan')), 10.5, np.zeros(3), 0, far))
show("confidence inf", lambda: reanchor(StampedPath(10., line, I, confidence=float('inf')), 10.5, np.zeros(3), 0, far))
show("confidence -1", lambda: reanchor(StampedPath(10., line, I, confidence=-1.0), 10.5, np.zeros(3), 0, far))
show("confidence 50", lambda: reanchor(StampedPath(10., line, I, confidence=50.0), 10.5, np.zeros(3), 0, far))
show("empty path", lambda: reanchor(StampedPath(10., np.zeros((0, 2)), I), 10.5, np.zeros(3), 0, far))
show("one point", lambda: reanchor(StampedPath(10., np.array([[0.5, 0.0]]), I), 10.5, np.zeros(3), 0, far))
show("all equal points", lambda: reanchor(StampedPath(10., np.zeros((8, 2)), I), 10.5, np.zeros(3), 0, far))
show("points 1e200", lambda: reanchor(StampedPath(10., line * 1e200, I), 10.5, np.zeros(3), 0, far))
show("points 1e30", lambda: reanchor(StampedPath(10., line * 1e30, I), 10.5, np.zeros(3), 0, far))
show("time nan", lambda: reanchor(StampedPath(float('nan'), line, I), 10.5, np.zeros(3), 0, far))
show("now nan", lambda: reanchor(StampedPath(10., line, I), float('nan'), np.zeros(3), 0, far))
# robot centre in an occupied cell, wall right across the path 0.3 m ahead
wall = lambda p: np.where(np.abs(p[:, 0]) < 0.05, 0.0, np.where(np.abs(p[:, 0] - 0.3) < 0.03, 0.0, np.maximum(0.05, np.abs(p[:, 0] - 0.3)) + 0.3))
show("centre occupied, wall at 0.3", lambda: reanchor(StampedPath(10., line, I), 10.5, np.zeros(3), 0, wall))
wall2 = lambda p: np.where(np.abs(p[:, 0]) < 0.05, 0.5, np.where(np.abs(p[:, 0] - 0.3) < 0.03, 0.0, np.maximum(0.05, np.abs(p[:, 0] - 0.3)) + 0.3))
show("centre free, wall at 0.3", lambda: reanchor(StampedPath(10., line, I), 10.5, np.zeros(3), 0, wall2))
