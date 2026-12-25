"""Finding 5, second part: what a far goal leaves behind, and a goal with yaw nan in the control half."""
import sys, resource; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
resource.setrlimit(resource.RLIMIT_AS, (6 << 30, 6 << 30))
ps, _ = packets(5.0)
print("packets", len(ps), "load", os.getloadavg()[0])
odom = Odom(); m = Mapping(g1.core_config(), prefix=P)
for p in ps[:20]: odom.write(p); m._next_background = 0; m.step()
def rounds(n=3):
    out = []
    for k in range(n):
        t = time.perf_counter(); c = time.process_time(); m.map.background(time.monotonic() + 100 * (k + 1)); out.append((round(time.perf_counter() - t, 2), round(time.process_time() - c, 2)))
    return out
m.map.planner.go_to([3.0, 0.5]); print("  goal (3, 0.5) before: rounds (wall, cpu) s", rounds(), "grid", m.map.grid.state.shape)
m.map.planner.go_to([300.0, 0.0]); print("  goal (300, 0): rounds", rounds(), "grid", m.map.grid.state.shape)
m.map.planner.go_to([150.0, 150.0]); print("  goal (150, 150): rounds", rounds(), "grid", m.map.grid.state.shape)
m.map.planner.cancel(); m.map.planner.go_to([3.0, 0.5]); print("  cancelled, goal (3, 0.5) again: rounds", rounds(), "grid", m.map.grid.state.shape)
r = Runner(m); time.sleep(0.2)
t = time.monotonic(); a = say("mapping", {"do": "cancel"}); print("  cancel ->", a, f"after {time.monotonic() - t:.2f} s")
r.end(); m.close(); odom.close(); clean()

from types import SimpleNamespace
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.runtime.messages import LocalView
n, cell, origin = 160, 0.05, np.array([-4., -4.])
view = LocalView(0.0, np.ones((n, n), np.uint8), np.zeros((n, n), np.float32), np.full((n, n), 4.0, np.float32), origin, SimpleNamespace(cell=cell, moving_speed=0.35), [])
for yaw in (0.5, float("nan"), float("inf"), 1e30):
    nav, q, v = LocalNavigator(NavigatorConfig()), np.array([0., 0., 0.]), np.zeros(3)
    try:
        for k in range(600):
            R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]]); T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
            G = Guidance.read(Guidance(0.1 * k, np.eye(4), Goal(1, np.array([1.5, 0.0]), yaw), np.array([q[:2], [1.5, 0.0]])).buffer())
            nav.accept(G)
            out = nav.step(0.1 * k, view, T, v, 0.15)
            v = v + (out.command - v) * np.array([0.25, 0.25, 0.5]); q += 0.1 * np.array([*(R @ v[:2]), v[2]])
            if out.mode.value in ("arrived", "failed"): break
        print(f"  control half, goal yaw {yaw}: {out.mode.value} after {0.1 * k:.1f} s at {np.round(q, 2).tolist()}, last command {np.round(out.command, 2).tolist()}, note {out.note!r}")
    except Exception as e:
        print(f"  control half, goal yaw {yaw}: raised {type(e).__name__}: {e} after {0.1 * k:.1f} s (an exception in the plan thread ends the control process)")
