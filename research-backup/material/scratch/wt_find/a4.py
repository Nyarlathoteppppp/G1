import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
from realtime import _core
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
c = NavigatorConfig()
d, rec = load(sys.argv[1])
def descend(f, x, y):
    out = [(x, y)]
    while len(out) < 2000:
        w = f[max(0, y - 1):y + 2, max(0, x - 1):x + 2]
        k = np.unravel_index(np.argmin(w), w.shape); y2, x2 = max(0, y - 1) + k[0], max(0, x - 1) + k[1]
        if f[y2, x2] >= f[y, x]: break
        x, y = x2, y2; out.append((x, y))
    return np.array(out)
for t in map(float, sys.argv[2].split(",")):
    r = min((r for r in rec if "local" in r), key=lambda r: abs(r["t"] - t))
    v = view(r); state = fill_pinholes(v.state)
    T_om = inv(r["T_map_odom"]); route = r["path"]
    path = transform(T_om, np.column_stack([route, np.zeros(len(route))]))[:, :2]
    src, cost = LocalNavigator._local_sources(path, r["q"][:2], v.grid_origin, state.shape, v.cell)
    f = _core.cost_to_go(_core.Grid(state, v.esdf, v.cell, v.grid_origin), src, cost, c.grid)
    x, y = np.floor((r["q"][:2] - v.grid_origin) / v.cell).astype(int)
    ij = descend(f, x, y)
    p = (ij + 0.5) * v.cell + v.grid_origin
    T_wo = r["T_true_map"] @ r["T_map_odom"]
    w = transform(T_wo, np.column_stack([p, np.zeros(len(p))]))[:, :2]
    st = state[ij[:, 1], ij[:, 0]]
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(w, axis=0), axis=1))])
    pick = [int(np.argmin(np.abs(s - v_))) for v_ in np.arange(0, s[-1] + 0.99, 1.0)]
    names = {0: "?", 1: "", 2: "X", 3: "D"}
    e = transform(T_wo, np.array([[*src[0], 0.0]]))[0, :2]
    lo = transform(T_wo, np.array([[*v.grid_origin, 0.0]]))[0, :2]
    print(f"t={r['t']:.1f} at ({r['pose'][0]:.2f},{r['pose'][1]:.2f}) window from ({lo[0]:.1f},{lo[1]:.1f}) size {state.shape[1]*v.cell:.1f} m, source ({e[0]:.1f},{e[1]:.1f}) rest {cost[0]:.1f}, field at robot {f[y, x]:.1f}, unknown on the way {float((st == 0).mean()):.0%}; local way:",
          [f"({w[k,0]:.1f},{w[k,1]:.1f}){names[int(st[k])]}" for k in pick])
