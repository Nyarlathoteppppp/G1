"""Finding 5: coordinates that no map can hold."""
import sys, resource; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
import json
resource.setrlimit(resource.RLIMIT_AS, (6 << 30, 6 << 30))      # protects the other users of this machine
ps, _ = packets(6.0)
print("packets", len(ps), "load", os.getloadavg()[0])
def goal(m):
    g = m.map.planner.goal
    return None if g is None else (g.id, None if g.position is None else np.round(g.position, 2).tolist(), g.yaw)
nan, inf = float("nan"), float("inf")
for q in ({"x": nan, "y": 0.0}, {"x": inf, "y": 0.0}, {"x": 1e19, "y": 0.0}, {"x": 1e5, "y": 1e5}, {"x": 1e4, "y": 1e4}, {"x": 2000.0, "y": 2000.0}, {"x": 500.0, "y": 0.0}, {"x": 300.0, "y": 300.0}, {"x": 3.0, "y": 0.5, "yaw": nan}, {"x": 3.0, "y": 0.5, "yaw": 1e30}):
    odom = Odom(); m = Mapping(g1.core_config(), prefix=P)
    for p in ps[:20]: odom.write(p); m._next_background = 0; m.step()
    m.map.planner.go_to([5.0, 0.0]); m._next_background = 0; m.step()
    r = Runner(m)
    a = say("mapping", {"do": "goto", **q})
    t0 = time.monotonic()
    for p in ps[20:30]:
        odom.write(p); time.sleep(0.1)
        if r.error is not None: break
    g = goal(m)
    cost = m.map.lat.table() if False else None
    print(f"  goto {q} -> {a}; thread {'died: ' + type(r.error).__name__ + ': ' + str(r.error)[:90] if r.error is not None else 'alive'}; goal {g}; grid {m.map.grid.state.shape}; path {None if m.map.planner.path is None else len(m.map.planner.path)}, exhausted {m.map.planner.exhausted}")
    r.end()
    if r.error is None:
        t = time.perf_counter(); m._next_background = 0; m.map.background(time.monotonic() + 5); print(f"      one background round {1e3 * (time.perf_counter() - t):.0f} ms")
    m.close(); odom.close()
clean()
