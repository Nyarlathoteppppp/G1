"""N: a goal far outside the map, and what the restarted process does with it."""
import sys, os, resource
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
cfg = g1.core_config()
resource.setrlimit(resource.RLIMIT_AS, (5 << 30, 5 << 30))
for goal in ((300.0, 150.0), (1500.0, 1500.0), (3000.0, 3000.0), (float("nan"), 1.0)):
    m = MapServer(cfg)
    for p in packets[:60]: m.on_packet(p)
    m.planner.go_to(goal)
    t = time.perf_counter()
    try:
        m.background(1000.0); r = f"planned in {time.perf_counter() - t:.1f} s, grid {m.grid.state.shape}, path {m.planner.path is not None}"
        if goal[0] < 1000:
            t = time.perf_counter(); m.background(1010.0); r += f", again {time.perf_counter() - t:.1f} s"
    except Exception as e:
        r = f"{type(e).__name__}: {str(e)[:100]}"
    print("goto", goal, "->", r, flush=True)
