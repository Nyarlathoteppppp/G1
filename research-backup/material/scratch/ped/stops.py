import numpy as np, sys
import realtime.tests.test_people as T
from realtime.simulation.world import Walker
w = T.hall(Walker([(4.0, 0.3), (2.0, 0.3)], speed=1.0, start=0.5))
for t, local, p, v in T.watch(w, 6.0):
    k = T.nearest(local, p[0])
    n = int((np.linalg.norm(T.obstacles(local) - p[0], axis=1) < 0.4).sum())
    if t > 2.0: print(f"{t:.1f} v {np.linalg.norm(v[0]):.1f} track", None if k is None else (np.round(k.position - p[0], 2), round(float(np.linalg.norm(k.velocity)), 2), "walks", k.walks, "hits", k.hits), "obstacle cells", n, "dyn", len(local.dynamic_index))
