"""J: an exploration after the control half has been restarted. The counters of the new control half start at zero, those the planner remembers do not."""
import copy, sys, time
import numpy as np
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.runtime.front import FrontEnd
from realtime.simulation.synthetic import walk
from realtime.simulation import world
w = world.office()
data = walk(w, 11.3, speed=0.5, stand=1000.0, seed=3, points=5000)
L, a = 10.0, 1.0
rows = data.imu[(data.imu[:, 0] >= a) & (data.imu[:, 0] < a + L)]
scans = [s for s in data.scans if a < s.t_end <= a + L + 1e-6]
core = RealtimeCore(g1.core_config()); core.on_imu(data.imu[data.imu[:, 0] < a])
n, phase, t_go, last = 0, "first", None, None
wall = time.time()
def out(text): print(f"{now:7.1f} s {text}", flush=True)
while time.time() - wall < 200 and phase != "end":
    k = 0
    for s in scans:
        j = int(np.searchsorted(rows[:, 0], s.t_end + 0.012))
        b = rows[k:j].copy(); b[:, 0] += n * L; k = j
        core.on_imu(b); c = copy.copy(s); c.t0 += n * L; c.t_end += n * L
        core.on_scan(c); now = c.t_end + 0.02
        core.background(now); o = core.plan(now)
        if o is not None: core.commit(o, now)
        core.guard(now + 0.005, executed=False)
        p, r = core.map.planner, core.map.report
        if phase == "first" and now > 4 and core.map.packet is not None:
            p.explore(); phase, t_go = "wait for one frontier to be given up", now
            if len(sys.argv) > 1: core.front.nav.give_up, core.front.nav.replan, p._seen = 0, 0, (0, 0)
        elif phase.startswith("wait") and (p._visited or (len(sys.argv) > 1 and now - t_go > 2)):
            out(f"first exploration: requests of the control half replan {r.replan} give_up {r.give_up}, remembered by the planner {p._seen}, frontiers put aside {len(p._visited)}")
            core.front = FrontEnd(core.cfg, core.lat, session=1000.0)                       # the control process has been restarted
            phase, t_new = "restarted", now
        elif phase == "restarted" and core.map.packet is not None and core.map.packet.session == 1000.0 and now - t_new > 5:
            core.map.stored.clear()                                                         # only to keep the old map out of this test
            p.explore(); phase, t_go = "second", now
            out(f"new session, second exploration ordered; the planner still remembers {p._seen}")
        elif phase == "second":
            state = (len(p._visited), None if p._frontier is None else tuple(np.round(p._frontier, 1)))
            if state != last: out(f"{now - t_go:.1f} s after the order: frontier {state[1]}, put aside {[np.round(v, 1).tolist() for v in p._visited]}, report of the control half: goal {r.goal_id} replan {r.replan} give_up {r.give_up}, mode {r.mode}"); last = state
            if now - t_go > 4: phase = "end"; break
    b = rows[k:].copy(); b[:, 0] += n * L; core.on_imu(b); n += 1
