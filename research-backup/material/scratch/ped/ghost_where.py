import numpy as np
from realtime.tests.test_people import watch, hall
from realtime.simulation.world import Walker
for t, local, p, v in watch(hall(Walker([(2.5, -3.5), (2.5, 3.5)], speed=1.0, start=1.0)), 5.0): pass
s = np.asarray(local.state); print(s.shape, "origin", np.asarray(local.grid_origin), [a for a in dir(local) if not a.startswith("_")])
c = local.config.cell; iy, ix = np.nonzero(s == 2); q = np.column_stack([ix, iy]) * c + np.asarray(local.grid_origin) + .5 * c
H, xe, ye = np.histogram2d(q[:, 0], q[:, 1], bins=[np.arange(-6.5, 6.6, 1), np.arange(-6.5, 6.6, 1)])
print("person at", p); print("rows: x from -6, columns: y from -6"); print(H.astype(int))
