import numpy as np
from realtime.tests.test_people import watch, hall
from realtime.simulation.world import Walker
for t, local, p, v in watch(hall(Walker([(2.0, -3.5), (2.0, 3.5)], speed=1.0, start=1.0)), 6.0):
    if t < 1.9: continue
    e = np.asarray(local.blind_edges); k = local.tracks
    d = np.linalg.norm(e - p[0], axis=1) if len(e) else np.zeros(0)
    print(f"{t:4.1f} person {p[0][0]:5.2f} {p[0][1]:5.2f} edges {len(e):3d}", "nearest to person %.2f far %.2f" % (d.min(), d.max()) if len(e) else "", [(round(float(q.position[0]), 2), round(float(q.position[1]), 2), round(float(np.linalg.norm(q.velocity)), 2), round(q.radius, 2), q.hits) for q in k], e[:3].round(2).tolist() if len(e) else "")
