"""Scores of the local planner in a recorded state."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
from realtime import _core
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig, _variant
d, rec = load(sys.argv[1])
np.set_printoptions(precision=2, suppress=True, linewidth=200)
for t in map(float, sys.argv[2].split(",")):
    r = min((r for r in rec if "local" in r), key=lambda r: abs(r["t"] - t))
    c = NavigatorConfig(); nav = LocalNavigator(c)
    v = view(r); state = fill_pinholes(v.state); grid = _core.Grid(state, v.esdf, v.cell, v.grid_origin)
    T_om = inv(r["T_map_odom"]); route = r["path"]
    q = r["q"]
    print(f"--- t={r['t']:.1f} {r['mode']}/{r['note']} world ({r['pose'][0]:.2f},{r['pose'][1]:.2f},{r['pose'][2]:.2f}) cmd {r['cmd']} clear {r['clear']:.2f} ttc {r['ttc']:.2f} vel {r['v']} reasons {r['reasons']} esdf {float(sample(v.esdf, v, q[:2])):.2f}")
    print("   clearance over relative yaw:", " ".join(f"{np.degrees(w):.0f}:{clearance(v, q[0], q[1], q[2] + w):.2f}" for w in np.arange(-1.6, 1.61, 0.2)))
    cs, sn = np.cos(q[2]), np.sin(q[2])
    print("   clearance stepping straight back:", " ".join(f"{b:.2f}:{clearance(v, q[0] - b * cs, q[1] - b * sn, q[2]):.2f}" for b in np.arange(0, 0.61, 0.1)),
          " left:", " ".join(f"{b:.2f}:{clearance(v, q[0] - b * sn, q[1] + b * cs, q[2]):.2f}" for b in np.arange(0, 0.41, 0.1)), " right:", " ".join(f"{b:.2f}:{clearance(v, q[0] + b * sn, q[1] - b * cs, q[2]):.2f}" for b in np.arange(0, 0.41, 0.1)))
    field = None
    if route is not None:
        path = transform(T_om, np.column_stack([route, np.zeros(len(route))]))[:, :2]
        src, cost = LocalNavigator._local_sources(path, q[:2], v.grid_origin, state.shape, v.cell)
        field = _core.cost_to_go(grid, src, cost, c.grid) if src is not None else None
    for name, cfg, kw in (("goto", c.local, dict(cost_to_go=field, speed_limit=r["limit"] or 0.5)), ("away", nav._away, dict(speed_limit=c.max_speed)), ("turn", nav._turn, dict(speed_limit=0.0, goal_distance=0.0, goal_yaw=q[2] + 0.6))):
        cfg.explain = True; cfg.creep = r["bias"]
        o = _core.plan_local(grid, q, r["v"], config=cfg, age=r["age"], **kw)
        tab = np.array(o.table); k = np.argsort(tab[:, 3])
        print(f"   {name}: {o.admissible} of {o.candidates} admissible, best {o.command} ttc {o.time_to_collision:.2f}")
        print("     vx vy wz | score goal heading clear miss min_clear"); print("     " + str(tab[k[:4]]).replace("\n", "\n     "))
        b = k[(tab[k, 0] < 0)][:3]; print("     best backward ones:\n     " + str(tab[b]).replace("\n", "\n     "))
