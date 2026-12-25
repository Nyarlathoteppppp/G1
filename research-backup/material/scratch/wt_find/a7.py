"""Replays the recorded stalls: what does the local planner choose, with the core given as argument 1?"""
import sys, glob; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib
core = corelib.use(sys.argv[1])
from replay import *
import replay
from realtime import _core
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from collections import Counter
assert _core is core
D = "/tmp/claude-0/s/952302915169/scratchpad/wt_find/"
c = NavigatorConfig(); nav = LocalNavigator(c)
for f, t0, t1 in (("b_moved8.pkl", 108, 167), ("b_new2.pkl", 60, 131), ("new9.pkl", 57.5, 183.4)):
    d, rec = load(D + f)
    rows = [r for r in rec if "local" in r and t0 <= r["t"] <= t1][::3]
    res = {k: Counter() for k in ("goto", "away", "turn")}
    for r in rows:
        v = view(r); q = r["q"]; c0 = clearance(v, *q)
        if c0 >= 0.03: continue
        state = fill_pinholes(v.state); grid = _core.Grid(state, v.esdf, v.cell, v.grid_origin)
        field = None
        if r["path"] is not None:
            path = transform(inv(r["T_map_odom"]), np.column_stack([r["path"], np.zeros(len(r["path"]))]))[:, :2]
            src, cost = LocalNavigator._local_sources(path, q[:2], v.grid_origin, state.shape, v.cell)
            field = _core.cost_to_go(grid, src, cost, c.grid) if src is not None else None
        for name, cfg, kw in (("goto", c.local, dict(cost_to_go=field, speed_limit=0.5)), ("away", nav._away, dict(speed_limit=c.max_speed)), ("turn", nav._turn, dict(speed_limit=0.0, goal_distance=0.0, goal_yaw=(r["goal_map"][2] + yaw_of(inv(r["T_map_odom"])) if r["goal_map"] is not None and r["goal_map"][2] is not None else q[2] + 0.8)))):
            cfg.creep = r["bias"]
            o = _core.plan_local(grid, q, r["v"], config=cfg, age=r["age"], **kw)
            e = np.asarray(o.trajectory)[min(9, len(o.trajectory) - 1)]
            gain = clearance(v, *e) - c0
            res[name]["leads away" if gain > 0.02 else "touches within 0.6 s" if o.time_to_collision < 0.6 else "stays"] += 1
    print(f, {k: {a: f"{b / max(1, sum(x.values())):.0%}" for a, b in sorted(x.items())} for k, x in res.items()}, "of", sum(res["goto"].values()), "tight steps")
