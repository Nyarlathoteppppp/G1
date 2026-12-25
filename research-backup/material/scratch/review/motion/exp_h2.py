"""H2: a search for a thing while the operator has taken over. The robot stands the whole time. Simulated time, synthetic sensor data, no camera."""
import copy, sys, time
import numpy as np
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.simulation.synthetic import walk
from realtime.simulation import world
class Silent:                                   # stands for a detector that has not seen the thing yet
    busy = False
    def submit(self, *a): return False
    def poll(self): return None
w = world.office()
data = walk(w, 11.3, speed=0.5, stand=1000.0, seed=3, points=5000)
L, a = 10.0, 1.0
rows = data.imu[(data.imu[:, 0] >= a) & (data.imu[:, 0] < a + L)]
scans = [s for s in data.scans if a < s.t_end <= a + L + 1e-6]
core = RealtimeCore(g1.core_config()); core.map.look_with(Silent())
core.on_imu(data.imu[data.imu[:, 0] < a])
t_go, armed, n, wall, was = None, False, 0, time.time(), None
while time.time() - wall < 270 and not (core.map.search is not None and core.map.search.done):
    k = 0
    for s in scans:
        j = int(np.searchsorted(rows[:, 0], s.t_end + 0.012))
        b = rows[k:j].copy(); b[:, 0] += n * L; k = j
        core.on_imu(b); c = copy.copy(s); c.t0 += n * L; c.t_end += n * L
        core.on_scan(c); now = c.t_end + 0.02
        core.background(now); o = core.plan(now)
        if o is not None: core.commit(o, now)
        g = core.guard(now + 0.005, remote_active=t_go is not None and 8.0 < now - t_go < 8.5, executed=False)
        if t_go is None and now > 4.0 and core.map.packet is not None: t_go = now; core.map.find("fire extinguisher", now)
        if t_go is not None and not armed and now - t_go > 0.6: armed = core.safety.arm(now)
        if core.map.search is not None and g.state.value != was: was = g.state.value; print(f"{now - t_go:6.1f} s gate {was}", flush=True)
        if core.map.search is not None and core.map.search.done: break
    b = rows[k:].copy(); b[:, 0] += n * L; core.on_imu(b); n += 1
print(f"{now - t_go:6.1f} s search:", core.map.search.state.value, "| log", core.map.search.log)
print("position of the robot", np.round(core.body_pose_map()[:2, 3], 2), "| gate", core.safety.state.value, "| frontiers put aside", len(core.map.planner._visited), f"| wall {time.time() - wall:.0f} s")
