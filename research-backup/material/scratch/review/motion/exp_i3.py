"""I3: the last turn next to a post in the closed-loop simulation (MuJoCo robot with the walking policy)."""
import sys, time
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import World
old, seed = sys.argv[1] == "old", int(sys.argv[2])
w = World(name="post")
w.floor(-4, -4, 4, 4).wall(-4, -4, 4, -4).wall(-4, 4, 4, 4).wall(-4, -4, -4, 4).wall(4, -4, 4, 4)
w.box(0.46, -0.10, 0, 0.66, 0.10, 1.3).box(-3, 2, 0, -2, 3, 1.0).box(1.5, -3, 0, 2.5, -2.4, 1.6)
w.start, w.goal = (0.0, 0.0, 1.17), (0.0, 0.0, -1.07)
sim = ClosedLoop(w, RunConfig(seed=seed, max_time=float(sys.argv[3])))
nav = sim.core.front.nav
if old: nav._turn = nav.cfg.local
seen, blocked, n = [], 0, 0
guard = sim.core.guard
def watch(t, **k):
    global blocked, n
    s = guard(t, **k)
    o = sim.core.last_nav
    if o is not None and o.note == "final turn" and s.state.value == "active":
        n += 1; blocked += "turn_blocked" in s.reasons
        if n % 250 == 1: seen.append((round(t, 1), "yaw", round(float(sim.robot.pose()[2]), 2), "at", np.round(sim.robot.pose()[:2], 2).tolist(), "planned", np.round(o.command, 2).tolist(), "released", np.round(s.command, 2).tolist(), s.reasons))
    return s
sim.core.guard = watch
r = sim.run()
print("old weights" if old else "new weights", "seed", seed, {k: r[k] for k in ("mode", "success", "safety", "time_s", "goal_distance_m", "collisions", "min_clearance_m", "wall_s")})
print("final turn: active cycles", n, "of these with turn_blocked", blocked, "| yaw at the end", round(float(sim.robot.pose()[2]), 2), "wanted -1.07")
for q in seen: print("  ", q)
print(r["timeline"], r["safety_events"][-4:])
