"""K: goal given, robot not armed for some seconds, then armed. What the drift observer has learned, and the first commands."""
import copy, sys, time
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import room, walk
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
data = walk(room(), 28.0, speed=0.5, stand=1000.0, seed=3, points=5000)
for wait in (0.2, 10.0):
    core = RealtimeCore(g1.core_config()); k = 0; t_go = armed = None; out = []
    for i, s in enumerate(data.scans):
        j = int(np.searchsorted(data.imu[:, 0], s.t_end + 0.012)); core.on_imu(data.imu[k:j]); k = j
        core.on_scan(s); now = s.t_end + 0.02
        if i % 2 == 0: core.background(now)
        o = core.plan(now)
        if o is not None: core.commit(o, now)
        for q in range(4): g = core.guard(now + 0.02 * q)
        if t_go is None and now > 4: t_go = now; core.map.planner.go_to([5.0, 0.0])
        if t_go and armed is None and now - t_go > wait and core.safety.arm(now): armed = now; bias = core.front.nav.drift.bias.copy()
        if armed and now - armed < 1.45: out.append((round(now - armed, 1), np.round(g.command, 2).tolist()))
    print(f"armed {wait} s after the goal: learned drift at that moment {np.round(bias, 3)}, released commands", out[4::4], "planner limit", core.cfg.navigator.max_speed, "m/s", core.cfg.navigator.max_yaw_rate, "rad/s")
