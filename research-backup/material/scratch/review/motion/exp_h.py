"""H: a robot that must not move (not armed, taken over) has its goal declared failed and its frontiers given up.
Synthetic sensor data of a robot that stands in the office scene, simulated time."""
import sys, time
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.simulation.synthetic import walk
from realtime.simulation import world
what, seconds = sys.argv[1], float(sys.argv[2])
w = world.office()
start = tuple(getattr(w, "start", (0.0, 0.0))[:2])
data = walk(w, 11.3, speed=0.5, stand=1000.0, start=start, seed=3, points=8000)
L, a = 10.0, 1.0
rows = data.imu[(data.imu[:, 0] >= a) & (data.imu[:, 0] < a + L)]
scans = [s for s in data.scans if a < s.t_end <= a + L + 1e-6]
core = RealtimeCore(g1.core_config())
core.on_imu(data.imu[data.imu[:, 0] < a])
import copy
print("start", start, "goal of the scene", getattr(w, "goal", None), "scans per loop", len(scans), flush=True)
last, given, t_go, armed = None, False, None, False
n = 0
wall = time.time()
while n * L < seconds and time.time() - wall < 270:
    k = 0
    for s in scans:
        j = int(np.searchsorted(rows[:, 0], s.t_end + 0.012))
        b = rows[k:j].copy(); b[:, 0] += n * L; k = j
        core.on_imu(b)
        c = copy.copy(s); c.t0 += n * L; c.t_end += n * L
        core.on_scan(c); now = c.t_end + 0.02
        core.background(now)
        o = core.plan(now)
        if o is not None: core.commit(o, now)
        takeover = what == "takeover" and t_go is not None and 2.0 < now - t_go < 2.5
        g = core.guard(now + 0.005, remote_active=takeover, executed=False)
        if not given and now > 5.0 and core.map.packet is not None:
            given, t_go = True, now
            if what == "goto": core.map.planner.go_to(np.array(start) + [2.5, 0.0])
            else: core.map.planner.explore()
        if what == "takeover" and given and not armed and now - t_go > 0.6: armed = core.safety.arm(now)
        p = core.map.planner
        state = (core.nav.mode.value, core.front.nav.give_up, len(p._visited), p.exhausted, g.state.value)
        if given and state != last and (last is None or state[1:] != last[1:] or state[0] in ("failed", "arrived")):
            print(f"{now - t_go:6.1f} s after the order: mode {state[0]}, given up {state[1]}, frontiers put aside {state[2]}, exhausted {state[3]}, gate {state[4]}, open frontiers {len(p.frontiers)}, command {np.round(g.command, 2)}", flush=True)
        last = state
    b = rows[k:].copy(); b[:, 0] += n * L; core.on_imu(b)
    n += 1
    if last and last[0] == "failed": break
if what == "takeover" and last[0] != "failed":
    print("arm again:", core.safety.arm(now), "frontiers put aside so far", [np.round(v, 1).tolist() for v in p._visited])
print("position of the robot (did not move):", np.round(core.body_pose_map()[:2, 3], 2), f"wall {time.time() - wall:.0f} s")
