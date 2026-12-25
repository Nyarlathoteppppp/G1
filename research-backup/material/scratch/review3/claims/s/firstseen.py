"""How far away is somebody when the real tracker first says that he walks (simulated scans), compared with the bench, which sees everybody at any distance?"""
import numpy as np
import realtime.tests.test_people as T
from realtime.config import g1
from realtime.simulation.world import Walker, World
c = g1.core_config().local_map; print("window of the local map: %d x %d cells of %.2f m = +-%.1f m" % (c.nx, c.ny, c.cell, 0.5 * c.nx * c.cell))
for angle in (0, 20, 45, 90):
    for speed in (0.8, 1.2, 1.6):
        a = np.radians(angle); u = np.array([np.cos(a), np.sin(a)]); w = World(name="hall").floor(-10, -10, 10, 10).wall(-9.5, -9.5, 9.5, -9.5).wall(-9.5, 9.5, 9.5, 9.5)
        w.walkers = [Walker([tuple(8.5 * u), tuple(0.5 * u)], speed=speed, start=0.5)]; first = None
        for t, local, p, v in T.watch(w, 0.5 + 7.5 / speed):
            k = [k for k in local.tracks if k.walks and np.linalg.norm(k.position - p[0]) < 0.6]
            if k and first is None: first = np.linalg.norm(p[0])
        print(f"from {angle:3d} deg at {speed} m/s: first known to walk at {first:.2f} m, {first/speed:.1f} s before he is there", flush=True)
