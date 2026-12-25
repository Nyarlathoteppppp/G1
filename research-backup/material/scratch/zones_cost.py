"""How long it takes to close areas on the local map and on a large global grid, and to make the returns for the gate."""
import time
import numpy as np
from realtime import _core
from realtime.mapping.no_go import Area, Fence, close, covered
from realtime.tests.test_safety_and_planner import Room
from realtime.geometry import make, rot

def best(f, n=30):
    t = []
    for _ in range(n):
        a = time.perf_counter(); f(); t.append(time.perf_counter() - a)
    return f"{1e3*np.median(t):.2f} (min {1e3*min(t):.2f}) ms"
rng = np.random.default_rng(0)
areas = [Area(f"l{k}", rng.uniform(-6, 6, (2, 2))) for k in range(5)] + [Area("p", np.array([[-3, -3], [3, -2], [2, 3], [-2, 2.0]]))]
view = Room(12.8).view()
f = Fence(areas, np.eye(4))
print("local map, 5 lines and an area:", best(lambda: f.on(view)))
print("   of it covered:", best(lambda: covered(view.state.shape, view.grid_origin, .05, f.areas)))
m = (covered(view.state.shape, view.grid_origin, .05, f.areas)).astype(np.uint8)
print("   of it distance transform:", best(lambda: _core.distance_transform(m)))
print("points for the gate:", best(lambda: f.points(np.eye(4))), len(f.points(np.eye(4))))
print("a new fence:", best(lambda: Fence(areas, np.eye(4))))
print("none near:", best(lambda: Fence([Area("x", areas[0].points + 90)], np.eye(4)).on(view)))
g = np.ones((2000, 2000), np.uint8)
big = [Area(f"l{k}", rng.uniform(-45, 45, (2, 2))) for k in range(20)] + [Area("p", np.array([[-30, -30], [30, -20], [20, 30], [-20, 20.0]]))]
print("100 x 100 m:", best(lambda: close(g, np.array([-50., -50.]), .05, big), 5), "distance transform", best(lambda: _core.distance_transform(g), 5))
