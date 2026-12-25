"""Somebody stands for 3 s and walks on. How long until the map says so, and how fast does it say he is then?"""
import sys, numpy as np
import realtime.tests.test_people as T
from realtime.simulation.world import Walker
class Pausing(Walker):
    def advance(self, dt, now, robot):
        if self.stop <= now < self.stop + 3.0: return
        super().advance(dt, now, robot)
    def velocity(self, now): return np.zeros(2) if self.stop <= now < self.stop + 3.0 else super().velocity(now)
late = []
for x in (1.2, 2.0, 3.5):
    for v in ((0.0, 0.0), (0.1, 0.0)):
        for seed in range(3):
            m = Pausing([(x, -2.5), (x, 3.5)], speed=1.0, start=0.5); m.stop = 3.0 + 0.1 * seed; t0 = m.stop + 3.0; seen = None; false = 0
            for t, local, p, _ in T.watch(T.hall(m), t0 + 2.0, seed, velocity=v):
                k = [k for k in local.tracks if np.linalg.norm(k.position - p[0]) < 0.45 and k.walks]
                if m.stop + 1.6 < t < t0: false += bool(k)
                if t > t0 + 0.05 and k and np.linalg.norm(k[0].velocity) > 0.3 and seen is None: seen = t - t0
            late.append((seen if seen is not None else 9.0, false))
late = np.array(late); print("until noticed: mean %.2f median %.2f worst %.2f s; scans in which he seemed to walk while he stood %d" % (late[:, 0].mean(), np.median(late[:, 0]), late[:, 0].max(), late[:, 1].sum()))
