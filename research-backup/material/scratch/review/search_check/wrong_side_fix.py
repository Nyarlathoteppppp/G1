"""Finding 2: does it help to demand a free line to a point 0.35 m in front of the thing, on the side from which it has been seen? Ideal grid of the simulated office."""
import sys

import numpy as np

from realtime import _core
from realtime.navigation.navigator import standoff_poses
from realtime.simulation.world import SCENES

rng = np.random.default_rng(int(sys.argv[1]))
world = SCENES["office"]()
cell, origin = 0.05, np.array([-2.0, -4.0])
gx, gy = np.meshgrid(origin[0] + (np.arange(304) + 0.5) * cell, origin[1] + (np.arange(160) + 0.5) * cell)
state, walls = np.ones(gx.shape, np.uint8), np.zeros(gx.shape, bool)
for i in world.items:
    if i.label in ("floor", "extinguisher"):
        continue
    m = (np.abs(gx - i.center[0]) <= i.size[0] / 2) & (np.abs(gy - i.center[1]) <= i.size[1] / 2) if i.shape == "box" else np.hypot(gx - i.center[0], gy - i.center[1]) <= i.size[0]
    state[m] = 2
    walls |= m & (i.label == "wall")
state[((gx < -1.6) | (gx > 13) | (gy < -3.6) | (gy > 3.6)) & (state == 1)] = 0
esdf = np.maximum(0, (_core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * cell).astype(np.float32)
grid = _core.Grid(state, esdf, cell, origin)


def crosses(a, b, g):
    n = max(2, int(np.linalg.norm(b - a) / 0.02))
    q = np.floor((a + (b - a) * np.linspace(0, 1, n)[:, None] - origin) / cell).astype(int)
    return bool(g[q[:, 1], q[:, 0]].any())


inner = [i for i in world.items if i.label == "wall" and abs(abs(i.center[1]) - 3.6) > 0.1 and abs(i.center[0] + 1.6) > 0.1 and abs(i.center[0] - 13) > 0.1]
free = np.column_stack(np.nonzero((state == 1) & (esdf > 0.45)))
for gap in (0.02, 0.10, 0.20):
    n = np.zeros(5, int)
    for _ in range(500):
        w = inner[rng.integers(len(inner))]
        along, side = rng.uniform(-0.5, 0.5) * (max(w.size[0], w.size[1]) - 0.5), rng.choice([-1, 1])
        ax = 1 if w.size[0] > w.size[1] else 0
        p, normal = np.array(w.center[:2], float), np.zeros(2)
        p[1 - ax] += along
        p[ax] += side * (w.size[ax] / 2 + gap)
        normal[ax] = side
        e = rng.uniform(-1.0, 1.0)                                 # seen from up to 57 degrees off the normal
        c, s = np.cos(e), np.sin(e)
        anchor = p + 0.35 * np.array([c * normal[0] - s * normal[1], s * normal[0] + c * normal[1]])
        y, x = free[rng.integers(len(free))]
        start = np.array([x + 0.5, y + 0.5]) * cell + origin
        poses = standoff_poses(grid, state, esdf, origin, cell, p, start, 1.09, 0.40)
        n[0] += 1
        n[1] += bool(poses)
        n[2] += bool(poses) and crosses(poses[0][0], p, walls)
        good = [q for q in poses if not crosses(q[0], anchor, state >= 2)]
        n[3] += bool(good)
        n[4] += bool(good) and crosses(good[0][0], p, walls)
    print(f"{gap:.2f} m in front of the wall: {n[0]} cases; now {n[1]} with a place, {n[2]} behind the wall; with the extra test {n[3]} with a place, {n[4]} behind the wall")
