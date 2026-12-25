import numpy as np
from realtime.tests.test_people import watch, hall, obstacles
from realtime.simulation.world import Walker
for name, route, loop in (("along", [(2.5, -3.5), (2.5, 3.5)], False), ("towards", [(4.5, 0.6), (1.2, 0.6)], True)):
    print("==", name)
    for t, local, p, v in watch(hall(Walker(route, speed=1.0, start=1.0, loop=loop)), 7.5):
        q = obstacles(local); q = q[(np.abs(q[:, 1]) < 4.5)]; far = q[np.linalg.norm(q - p[0], axis=1) > .6]
        k = round(t * 10)
        if k in (12, 14, 16, 20, 30, 45, 60) or (loop and k in (40, 44, 48, 52)):
            z = np.asarray(local.occupied_voxels, float).reshape(-1, 4) if not callable(local.occupied_voxels) else np.asarray(local.occupied_voxels(), float).reshape(-1, 4)
            g = z[(np.abs(z[:, 1]) < 4.5) & (z[:, 2] > .12) & (np.linalg.norm(z[:, :2] - p[0], axis=1) > .6)]
            print(f"t {t:.1f} person {p[0].round(2)} tracks {[(k.position.round(2).tolist(), k.velocity.round(2).tolist(), k.hits) for k in local.tracks]} ghost cells {len(far)}", "x", far[:, 0].round(2).min(initial=99), far[:, 0].max(initial=-99).round(2), "y", far[:, 1].min(initial=99).round(2), far[:, 1].max(initial=-99).round(2), "| occupied voxels", len(g), "z", np.round(np.unique(np.round(g[:, 2] / .2) * .2), 1) if len(g) else "")
