"""Recorded moved 7: which way does the local field lead now, compared with the route?  a8.py FILE.pkl times"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
import time
from realtime import _core
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
nav = LocalNavigator(NavigatorConfig()); c = nav.cfg
d, rec = load(sys.argv[1]); ms = []
def descend(f, x, y, reach):
    out = [(x, y)]; gone = 0
    while gone < reach:
        w = f[max(0, y - 1):y + 2, max(0, x - 1):x + 2]; k = np.unravel_index(np.argmin(w), w.shape); y2, x2 = max(0, y - 1) + k[0], max(0, x - 1) + k[1]
        if f[y2, x2] >= f[y, x]: break
        gone += np.hypot(x2 - x, y2 - y); x, y = x2, y2; out.append((x, y))
    return out
for t in map(float, sys.argv[2].split(",")):
    r = min((r for r in rec if "local" in r), key=lambda r: abs(r["t"] - t))
    v = view(r); state = fill_pinholes(v.state)
    path = transform(inv(r["T_map_odom"]), np.column_stack([r["path"], np.zeros(len(r["path"]))]))[:, :2]
    src, cost = LocalNavigator._local_sources(path, r["q"][:2], v.grid_origin, state.shape, v.cell)
    T = r["T_true_map"] @ r["T_map_odom"]; w = lambda p: tuple(np.round(transform(T, np.array([[*p, 0.0]]))[0, :2], 1).tolist())
    x, y = np.floor((r["q"][:2] - v.grid_origin) / v.cell).astype(int)
    row = []
    for s in (state, None):
        t0 = time.perf_counter()
        s = nav._only_along(path, state, v.grid_origin, v.cell) if s is None else s
        ms.append(1e3 * (time.perf_counter() - t0))
        f = _core.cost_to_go(_core.Grid(s, v.esdf, v.cell, v.grid_origin), src, cost, c.grid)
        e = descend(f, x, y, 2.0 / v.cell)[-1]
        row.append((w((np.array(e) + 0.5) * v.cell + v.grid_origin), round(float(f[y, x]), 1)))
    seg = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]); k = int(np.argmin(np.linalg.norm(path - r["q"][:2], axis=1)))
    ahead = path[min(len(path) - 1, int(np.searchsorted(seg, seg[k] + 2.0)))]
    print(f"t={r['t']:.0f} robot {w(r['q'][:2])}: 2 m ahead on the route {w(ahead)}, field before {row[0]}, field now {row[1]}")
print(f"closing the ground takes {np.mean(ms[1::2]):.2f} ms")
