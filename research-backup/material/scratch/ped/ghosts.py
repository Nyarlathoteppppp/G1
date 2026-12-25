"""ghosts.py [SECONDS]: obstacle cells of the local map where nothing stands, while somebody walks about in an empty hall"""
import sys
import numpy as np
from realtime import _core
from realtime.tests.test_people import watch, hall
from realtime.simulation.world import Walker
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
scenes = {"once along": [Walker([(2.5, -3.5), (2.5, 3.5)], speed=1.0, start=1.0)],
          "to and fro": [Walker([(2.5, -3.5), (2.5, 3.5)], speed=1.0, start=1.0, loop=True)],
          "towards and back": [Walker([(4.5, 0.6), (1.2, 0.6)], speed=1.0, start=1.0, loop=True)],
          "two people": [Walker([(2.5, -3.5), (2.5, 3.5)], speed=1.0, start=1.0, loop=True), Walker([(-3, 2), (3, 2)], speed=1.2, start=1.0, loop=True)]}
for name, people in scenes.items():
    per, near, age = [], [], []
    for t, local, p, v in watch(hall(*people), secs):
        if t < 2.0: continue
        s = np.asarray(local.state); c = local.cell if hasattr(local, "cell") else local.config.cell; o = np.asarray(local.grid_origin)
        iy, ix = np.nonzero(s == 2); q = np.column_stack([ix, iy]) * c + o + 0.5 * c
        ok = (np.abs(q[:, 1]) < 4.5) & (np.abs(q[:, 0]) < 5.5)
        d = np.min([np.linalg.norm(q - k, axis=1) for k in p], axis=0) if len(q) else np.zeros(0)
        per.append(int((ok & (d > 0.55)).sum())); near.append(int((ok & (d <= 0.55)).sum()))
    per = np.array(per); print(f"{name:18s} scans {len(per)}, with ghosts {np.mean(per > 0):.2f}, cells mean {per.mean():.1f} max {per.max()} | cells under people mean {np.mean(near):.1f}")
