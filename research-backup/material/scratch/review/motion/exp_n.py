"""N: result() of the wall-clock simulation when the search has 'found' a thing that is another one. Only the bookkeeping is called, nothing is simulated.
G3: a search that waits for the vector of its phrase, and the odometry starts anew meanwhile. In-process, synthetic data, robot stands."""
import copy, time
from types import SimpleNamespace
import numpy as np
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.runtime.front import FrontEnd
from realtime.simulation import world
from realtime.simulation.live_robot import LiveRobot
from realtime.simulation.synthetic import walk
w = world.office()
T = np.eye(4); T[:3, 3] = (5.4, 0.1, 0.8)                                  # the robot stands in front of the carton
me = SimpleNamespace(robot=SimpleNamespace(pose=lambda: T[:3, 3], collisions=0, fallen=False, contacts=[], t=30.0), world=w, find="extinguisher", errors=[],
                     final={"mode": "arrived", "time_s": 21.0, "search": {"state": "found", "thing": [6.09, 0.15, 0.4]}}, min_clearance=0.5, min_walker=np.inf, sessions=1, events=[])
try:
    r = LiveRobot.result(me); print("N:", {k: r[k] for k in ("success", "mode", "goal_distance_m")}, "| thing asked for really at", [i.center for i in w.items if i.label == "extinguisher"])
except Exception as e: print("N: stub incomplete:", type(e).__name__, e)

class Silent:
    busy = False
    def submit(self, *a): return False
    def poll(self): return None
data = walk(w, 6.3, speed=0.5, stand=1000.0, seed=3, points=5000)
L, a = 5.0, 1.0
rows = data.imu[(data.imu[:, 0] >= a) & (data.imu[:, 0] < a + L)]; scans = [s for s in data.scans if a < s.t_end <= a + L + 1e-6]
core = RealtimeCore(g1.core_config()); core.map.look_with(Silent()); core.on_imu(data.imu[data.imu[:, 0] < a])
n, wall, t_find, t_new, last = 0, time.time(), None, None, None
while time.time() - wall < 100 and not (t_new and now - t_new > 9):
    k = 0
    for s in scans:
        j = int(np.searchsorted(rows[:, 0], s.t_end + 0.012)); b = rows[k:j].copy(); b[:, 0] += n * L; k = j
        core.on_imu(b); c = copy.copy(s); c.t0 += n * L; c.t_end += n * L
        core.on_scan(c); now = c.t_end + 0.02; core.background(now); o = core.plan(now)
        if o is not None: core.commit(o, now)
        core.guard(now + 0.005, executed=False)
        if t_find is None and now > 4 and core.map.packet is not None: t_find = now; core.map.find("extinguisher", now)
        if t_find and t_new is None and now - t_find > 1.0: t_new = now; core.front = FrontEnd(core.cfg, core.lat, session=1000.0)
        if t_find:
            g = core.map.planner.goal; st = (core.map.search.state.value, None if g is None else g.id, core.map.packet is not None and core.map.packet.session)
            if st != last: print(f"G3: {now - t_find:5.1f} s after find, {'no restart yet' if t_new is None else f'{now - t_new:.1f} s after the restart'}: search {st[0]}, goal {st[1]}, odometry session {st[2]}", flush=True); last = st
    b = rows[k:].copy(); b[:, 0] += n * L; core.on_imu(b); n += 1
