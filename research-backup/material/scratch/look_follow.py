import sys; sys.path.insert(0, "/home/user/G1")
import numpy as np
from realtime.tests.test_path_model import walk, StampedPath
for curve in (0.35, 0.2, 0.1):
    x = np.linspace(0.25, 2.5, 10)
    left = StampedPath(9.6, np.column_stack([x, curve * x ** 2]), np.eye(4), goal_id=1)
    for f in (None, 0.2, 0.6, 1.5):
        o = walk(f, left)
        print(curve, f, o.command.round(3), o.prior.reason, round(o.prior.weight, 3), None if o.prior.path is None else o.prior.path[-1].round(2))
