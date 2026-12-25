import sys, importlib; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import numpy as np
import t_turn
from t_turn import Room
m = importlib.import_module(sys.argv[1]); d = eval(sys.argv[2]); start = eval(sys.argv[3]); yaw = float(sys.argv[4]); T = float(sys.argv[5])
nav = m.LocalNavigator(m.NavigatorConfig()); step0 = nav.step; last = [None, -9]
def step(now, view, T_, v, age, released=None):
    out = step0(now, view, T_, v, age, released=released)
    q = np.array([T_[0, 3], T_[1, 3], np.arctan2(T_[1, 0], T_[0, 0])])
    k = (out.note, out.mode.value)
    if k != last[0] or now - last[1] > 0.95:
        last[:] = [k, now]
        print(f"{now:5.1f} ({q[0]:5.2f},{q[1]:5.2f},{q[2]:5.2f}) dist {np.hypot(*q[:2]):.2f} left {np.angle(np.exp(1j * (yaw - q[2]))):5.2f} {k[1]}/{k[0]} cmd {np.round(out.command, 2)} bias {np.round(nav.drift.bias, 3)} v {np.round(v, 2)}")
    return out
nav.step = step
print(t_turn.walk(Room(), start, (0.0, 0.0), yaw, T, drift=d, nav=nav))
