import time, numpy as np
from realtime import _core
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
nav = LocalNavigator(NavigatorConfig())
state = np.zeros((256, 256), np.uint8); state[60:200, 60:200] = 1; state[60:200, 200] = 2
esdf = (_core.distance_transform((state == 2).astype(np.uint8)) * 0.05).astype(np.float32)
path = np.array([[0, 0], [2, 0.3], [4, 1], [9, 2.0]], float)
o = np.array([-6.4, -6.4])
def t(f, n=200):
    a = []
    for _ in range(n):
        s = time.perf_counter(); f(); a.append(time.perf_counter() - s)
    return round(float(np.median(a)) * 1e3, 2), round(float(np.percentile(a, 95)) * 1e3, 2)
c = nav.cfg
print("only_along ms (median, p95)", t(lambda: nav._only_along(path, state, o, 0.05)))
g = _core.Grid(state, esdf, 0.05, o)
print("cost_to_go ms", t(lambda: _core.cost_to_go(g, np.array([[4.0, 1.0]]), np.zeros(1, np.float32), c.grid)))
