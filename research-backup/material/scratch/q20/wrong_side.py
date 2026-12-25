"""Finding 2: how often does `resolve` choose the other side of a wall for a thing at a wall? Ideal grid of the project's office scene, random robot places.
A: robot anywhere (thing known from a stored map). B: robot sees the thing from where it is (first seen in this run)."""
import sys

import numpy as np

from realtime import _core
from realtime.semantic_memory.resolve import ResolveConfig, Target, resolve
from realtime.simulation.world import SCENES

rng = np.random.default_rng(int(sys.argv[1]))
world = SCENES["office"]()
cell, origin = 0.05, np.array([-2.0, -4.0])
gx, gy = np.meshgrid(origin[0] + (np.arange(304) + 0.5) * cell, origin[1] + (np.arange(160) + 0.5) * cell)
state, walls = np.ones(gx.shape, np.uint8), np.zeros(gx.shape, bool)
for i in world.items:
    if i.label in ("floor", "extinguisher"):
        continue
    if i.shape == "box":
        m = (np.abs(gx - i.center[0]) <= i.size[0] / 2) & (np.abs(gy - i.center[1]) <= i.size[1] / 2)
    else:
        m = np.hypot(gx - i.center[0], gy - i.center[1]) <= i.size[0]
    state[m] = 2
    walls |= m & (i.label == "wall")
outside = (gx < -1.6) | (gx > 13) | (gy < -3.6) | (gy > 3.6)
state[outside & (state == 1)] = 0
esdf = np.maximum(0, (_core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * cell).astype(np.float32)


def crosses(a, b, grid):
    n = max(2, int(np.linalg.norm(b - a) / 0.02))
    q = np.floor((a + (b - a) * np.linspace(0, 1, n)[:, None] - origin) / cell).astype(int)
    return bool(grid[q[:, 1], q[:, 0]].any())


inner = [i for i in world.items if i.label == "wall" and abs(abs(i.center[1]) - 3.6) > 0.1 and abs(i.center[0] + 1.6) > 0.1 and abs(i.center[0] - 13) > 0.1]
free = np.column_stack(np.nonzero((state == 1) & (esdf > 0.45)))
for gap in (0.02, 0.10, 0.20):
    n = {"A": [0, 0, 0], "B": [0, 0, 0]}
    tries = 0
    while tries < 400:
        tries += 1
        w = inner[rng.integers(len(inner))]
        along = rng.uniform(-0.5, 0.5) * (max(w.size[0], w.size[1]) - 0.5)
        side = rng.choice([-1, 1])
        e = rng.uniform(-1.2, 1.2)                     # seen from up to 69 degrees off the normal
        nrm = np.array([0.0, side]) if w.size[0] > w.size[1] else np.array([side, 0.0])
        seen = np.array([np.cos(e) * nrm[0] - np.sin(e) * nrm[1], np.sin(e) * nrm[0] + np.cos(e) * nrm[1]])
        if w.size[0] > w.size[1]:
            p = np.array([w.center[0] + along, w.center[1] + side * (w.size[1] / 2 + gap)])
        else:
            p = np.array([w.center[0] + side * (w.size[0] / 2 + gap), w.center[1] + along])
        y, x = free[rng.integers(len(free))]
        start = np.array([x + 0.5, y + 0.5]) * cell + origin
        z = 0.525
        r = 0.09
        d = max(0.9, min((1.2 - z) / np.tan(np.clip(0.88 - 0.09, 0.2, 1.4)) - r, 2.0))
        pts = np.array([*p, z]) + r * np.array([[1.0, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]])
        q = resolve(0, [Target(pts, 0.1, 0.6, "x", d, seen)], start, state, esdf, origin, cell, ResolveConfig(), lambda a, b: False)
        kinds = ["A"] + (["B"] if np.linalg.norm(start - p) < 8 and not crosses(start, p + (start - p) / np.linalg.norm(start - p) * 0.02, state >= 2) else [])
        for k in kinds:
            n[k][0] += 1
            n[k][1] += q.ok
            n[k][2] += q.ok and crosses(q.position, p, walls)
    print(f"thing {gap:.2f} m in front of a 12 cm inner wall: " + "; ".join(f"{k}: {v[0]} cases, {v[1]} with a standing place, {v[2]} of them behind the wall ({v[2] / max(1, v[1]):.0%})" for k, v in n.items()))
