"""Way to a known goal: the length of the global route, where the robot goes, and how much unknown ground the local way (without the fix) crosses."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
from realtime import _core
d, rec = load(sys.argv[1]); t0, t1, dt = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]); tl = -9; w = 0; pp = None
for r in rec:
    if not (t0 <= r["t"] <= t1): continue
    p = r["pose"]; w += 0 if pp is None else np.hypot(*(p[:2] - pp[:2])); pp = p
    if r["t"] - tl < dt or r.get("path") is None or "local" not in r: continue
    tl = r["t"]; v = view(r); q = np.asarray(r["path"]); L = np.linalg.norm(np.diff(q, axis=0), axis=1).sum()
    T = inv(r["T_map_odom"]); path = transform(T, np.c_[q, np.zeros(len(q))])[:, :2]
    st = fill_pinholes(v.state); g = _core.Grid(st, v.esdf, v.cell, v.grid_origin)
    from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
    n = LocalNavigator(NavigatorConfig()); src, cost = n._local_sources(path, r["q"][:2], v.grid_origin, st.shape, v.cell)
    out = []
    if src is not None:
        for s2 in (st, n._only_along(path, st, v.grid_origin, v.cell)):
            f = _core.cost_to_go(_core.Grid(s2, v.esdf, v.cell, v.grid_origin), src, cost, n.cfg.grid)
            x, y = np.floor((r["q"][:2] - v.grid_origin) / v.cell).astype(int); c = [(x, y)]; ln = 0; un = 0
            for _ in range(600):
                b = min(((f[y + dy, x + dx], x + dx, y + dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx or dy) and 0 <= x + dx < f.shape[1] and 0 <= y + dy < f.shape[0]), default=None)
                if b is None or not b[0] < f[y, x]: break
                ln += np.hypot(b[1] - x, b[2] - y) * v.cell; x, y = b[1], b[2]; un += st[y, x] == 0; c.append((x, y))
            e = transform(r["T_true_map"] @ r["T_map_odom"], np.array([[*(np.array(c[min(len(c) - 1, 40)]) * v.cell + v.grid_origin), 0.0]]))[0, :2]
            out.append(f"to_go {f[int((r['q'][1] - v.grid_origin[1]) / v.cell), int((r['q'][0] - v.grid_origin[0]) / v.cell)]:5.1f} m, {un / max(1, len(c)):4.0%} unknown, 2 m on ({e[0]:5.2f},{e[1]:5.2f})")
    print(f"{r['t']:5.1f} at ({p[0]:5.2f},{p[1]:5.2f},{p[2]:5.2f}) walked {w:4.1f} route {L:4.1f} m | as before: {out[0] if out else '-'} | with the fix: {out[1] if out else '-'}")
