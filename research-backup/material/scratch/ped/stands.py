"""stands.py: somebody walks up to a place and stands there for 12 s. How often does the map take him for a walker again, and is there a moment
when he is neither in the list nor in the map?"""
import sys, numpy as np
import realtime.tests.test_people as T
from realtime.simulation.world import Walker
rows = []
for (x, y0, y1) in ((2.0, -2.5, 0.0), (1.2, -2.5, 0.3), (3.5, -2.5, 0.5), (5.0, -2.5, 0.0)):
    for v in ((0.0, 0.0), (0.1, 0.0)):
        for seed in range(2):
            w = T.hall(Walker([(x, y0), (x, y1)], speed=1.0, start=0.5)); stop = 0.5 + abs(y1 - y0); was, again, missing, fastest, first = True, 0, 0, 0.0, None
            for t, local, p, _ in T.watch(w, stop + 8.0, seed, velocity=v):
                if t <= stop: continue
                k = [k for k in local.tracks if np.linalg.norm(k.position - p[0]) < 0.4]; walks = any(q.walks for q in k); listed = any(q.walks or (q.hits >= 2 and np.linalg.norm(q.velocity) > 0.21) for q in k)
                cells = int((np.linalg.norm(T.obstacles(local) - p[0], axis=1) < 0.4).sum())
                if cells and first is None: first = t - stop
                if walks and not was: again += 1
                was = walks; missing += not listed and cells < 3
                if t > stop + 1.5: fastest = max([fastest] + [float(np.linalg.norm(q.velocity)) for q in k])
            rows.append((again, missing)); print(f"x {x} robot {v[0]} seed {seed}: walks again {again} times, neither listed nor in the map {missing} scans, in the map after {first} s, fastest {fastest:.2f}", flush=True)
print("ALL", np.sum(rows, 0))
