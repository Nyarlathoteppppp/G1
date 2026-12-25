"""Standing place for a thing at a wall with a mapped room on the other side."""
import numpy as np

from realtime import _core
from realtime.semantic_memory.resolve import ResolveConfig, Target, resolve

cell, n = 0.05, 200
state = np.ones((n, n), np.uint8)                                   # 10 x 10 m, all free
state[[0, -1]] = state[:, [0, -1]] = 2
y_wall = np.s_[100:103]                                             # wall y = 5.00 ... 5.15 with a door at x = 8 ... 9
state[y_wall] = 2
state[y_wall, 160:180] = 1
esdf = np.maximum(0, (_core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * cell).astype(np.float32)
for gap in (0.05, 0.10, 0.15, 0.20, 0.25):
    p = np.array([3.0, 5.15 + gap, 0.6])                            # centre of the thing, `gap` in front of the wall, in the upper room (y > 5.15)
    for name, start in (("lower room, close to the wall", (3.0, 3.5)), ("lower room, at the door", (8.5, 4.0)), ("upper room", (6.0, 7.0))):
        r = resolve(0, [Target(p + 0.05 * np.array([[1.0, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]]), 0.1, 0.6, "x", 0.9)], np.array(start), state, esdf, np.zeros(2), cell, ResolveConfig(), lambda eye, q: False)
        print(f"thing {gap:.2f} m in front of the wall, robot in the {name:30s}: {r.status.value}, stands at {None if r.position is None else r.position.round(2)} -> {'WRONG SIDE of the wall' if r.position is not None and r.position[1] < 5 else 'right side'}")
