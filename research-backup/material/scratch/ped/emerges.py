"""Somebody comes out from behind the end of a wall. How long from the first glimpse until the map knows that he walks, and what does it say then?"""
import sys, numpy as np
import realtime.tests.test_people as T
from realtime.simulation.world import Walker
rows = []
for d in (1.0, 1.6, 2.4):                      # his line is this far from the robot, the wall 0.45 m closer
    for speed in (0.8, 1.2):
        for v in ((0.0, 0.0), (0.1, 0.0)):
            for seed in range(2):
                w = T.hall(Walker([(d, -3.5), (d, 3.5)], speed=speed, start=0.3)); w.box(d - 0.57, -3.5, 0.0, d - 0.45, -0.3, 2.5)
                glimpse = seen = None; err = []
                for t, local, p, vel in T.watch(w, 0.3 + 6.0 / speed, seed, velocity=v):
                    eye = np.array(v) * t; edge = np.array([d - 0.45, -0.3]) if eye[0] < d - 0.45 else np.array([d - 0.57, -0.3]); a = edge - eye; a = a / np.linalg.norm(a); side = np.array([-a[1], a[0]])
                    out = (p[0] - eye) @ side + 0.22                       # how much of him has passed the line of sight along the end of the wall
                    if glimpse is None and out > 0.05: glimpse = t
                    if glimpse is None or t - glimpse > 1.5: continue
                    k = [k for k in local.tracks if np.linalg.norm(k.position - p[0]) < 0.45 and k.walks]
                    if k and seen is None: seen = t - glimpse
                    if k and t - glimpse > 0.6: err.append(np.linalg.norm(k[0].velocity - vel[0]))
                rows.append((9.0 if seen is None else seen, np.max(err) if err else np.nan))
r = np.array(rows); print("until known to walk: mean %.2f worst %.2f s, never %d of %d; worst error of the velocity from 0.6 s on: mean %.2f max %.2f m/s" % (r[r[:, 0] < 9, 0].mean(), r[r[:, 0] < 9, 0].max(), (r[:, 0] >= 9).sum(), len(r), np.nanmean(r[:, 1]), np.nanmax(r[:, 1])))
