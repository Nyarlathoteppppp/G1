import numpy as np
from realtime.config import g1
from realtime.geometry import make, rot
from realtime.mapping.consistency import ConsistencyCheck
from realtime.mapping.global_grid import FREE
from realtime.runtime.map_server import MapServer
import realtime.tests.conftest as T
run = getattr(T.run, "__wrapped__", None) or T.run._get_wrapped_function()
run = run()
m = T.feed(MapServer(g1.core_config()), run[1])
check, k = ConsistencyCheck(m.grid, m.color), m.backend.keyframes[-1]
c0, ground = k.points(), float(k.T_map_imu[2, 3] + run[1][-1].ground_offset)
away = c0[:, :2] / np.linalg.norm(c0[:, :2], axis=1, keepdims=True)
for s in (0.0, 0.03, 0.05):
    cloud = np.column_stack([c0[:, :2] + np.random.default_rng(0).normal(0, s, (len(c0), 1)) * away, c0[:, 2]]).astype(np.float32)
    right, turned = check(k.T_map_imu, cloud, ground), check(make(rot("z", np.pi / 2) @ k.T_map_imu[:3, :3], k.T_map_imu[:3, 3]), cloud, ground)
    new = turned.points < 0
    p = cloud @ k.T_map_imu[:3, :3].T + k.T_map_imu[:3, 3]
    q, inside = check._cells(p[:, :2])
    st, d = np.full(len(p), -1), np.full(len(p), 9.0)
    st[inside], d[inside] = check.state[q[:, 1], q[:, 0]], check.esdf[q[:, 1], q[:, 0]]
    fits_old = (st >= FREE) & (d < 0.15 + 0.5 * check.cell)
    rest = new & (right.points <= 0)
    print(s, "new", new.sum(), "explained", round((right.points[new] > 0).mean(), 3), "old rule", round((fits_old & (right.points > 0))[new].mean(), 3), "| not explained:", rest.sum(),
          "distance to structure", np.round(np.percentile(d[rest], [5, 50, 95]), 2), "height", np.round(np.percentile(p[rest, 2] - ground, [5, 50, 95]), 2), "farther than 0.175", round((d[rest] >= 0.175).mean(), 2))
