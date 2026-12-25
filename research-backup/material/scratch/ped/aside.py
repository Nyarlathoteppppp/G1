import sys, numpy as np
import realtime.tests.test_people as T
from realtime.simulation.world import Walker
for px, py in ((0.475, -1.729), (0.513, -1.734), (0.553, -1.74)):
    for seed in range(3):
        w = T.hall(Walker([(0.9, 3.0), (0.9, -2.7)], speed=1.2, start=0.5, loop=True)); w.cylinder(px, py, 0.0, 0.25, 2.5); out = []; turned = 0.5 + 5.7 / 1.2
        for t, local, p, v in T.watch(w, turned + 1.6, seed, velocity=(0.1, 0.0)):
            if t > 1.5 and not 0 <= t - turned < 0.3:
                k = T.nearest(local, p[0])
                out.append([t - turned, k.position[0] - p[0][0], k.velocity[0], k.position[1] - p[0][1]])
        o = np.array(out); print(px, seed, "worst aside", np.round(np.abs(o[:, 1]).max(), 3), "at", round(o[np.abs(o[:, 1]).argmax(), 0], 2), "| vx", np.round(np.abs(o[:, 2]).max(), 3), "at", round(o[np.abs(o[:, 2]).argmax(), 0], 2), "| along", np.round(np.abs(o[:, 3]).max(), 3))
