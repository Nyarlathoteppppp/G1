"""next_view called directly: a corridor of a given width, the robot anywhere in it (0.45 m from a wall at least), the surfaces behind it have not been looked at.
    wt_run.sh WORKTREE hall_places.py"""
import os
from types import SimpleNamespace
import numpy as np
from realtime import _core
from realtime.mapping.global_grid import FREE, OBSTACLE
from realtime.semantic_memory.coverage import CoverageConfig, next_view, surfaces

rng = np.random.default_rng(0)
cell, c = 0.05, CoverageConfig()
clear = SimpleNamespace(first_solid=lambda eye, p, *a: np.full(len(p), -1))
print("switches", [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")])
for width in (0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.8):
    none = 0
    for _ in range(300):
        o = rng.uniform(0, 1, 2)                                   # where the grid of the map begins relative to the building
        origin = np.array([-8.0, -3.0]) - o * 0.5
        h, w = int(6.5 / cell), int(16.5 / cell)
        y = (np.arange(h) + 0.5) * cell + origin[1]
        x = (np.arange(w) + 0.5) * cell + origin[0]
        state = np.zeros((h, w), np.uint8)
        inside = (np.abs(y) < width / 2)[:, None] & (np.abs(x) < 6)[None, :]
        state[inside] = FREE
        ring = (np.abs(y) < width / 2 + 0.1)[:, None] & (np.abs(x) < 6.1)[None, :] & ~inside
        state[ring] = OBSTACLE
        esdf = np.maximum(0, (_core.distance_transform((state >= OBSTACLE).astype(np.uint8)) - 0.5) * cell).astype(np.float32)
        side = max(0.0, width / 2 - 0.45)
        start = np.array([0.0, rng.uniform(-side, side)])
        s = surfaces(state, origin, cell)
        grid = _core.Grid(state, esdf, cell, origin)
        travel = _core.cost_to_go(grid, start[None], np.zeros(1, np.float32), _core.GridPlannerConfig())
        none += next_view(s[s[:, 0] < -0.3], state, esdf, origin, cell, travel, start, 0.0, 0.0, 1.2, clear, c) is None
    print(f"corridor {width:.1f} m: no viewing place in {none / 3:.0f} % of 300 cases")
