"""pic.py FILE T...: the recorded local map around the robot as text. # static, G ghost, w obstacle where a person is now, ? unknown, R robot, 0-2 walkers"""
import sys
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
from realtime.geometry import inv, transform
o = full(sys.argv[1]); G = o.d["T_true_odom"]; I = inv(G)
for t in map(float, sys.argv[2:]):
    i = int(np.argmin(np.abs(o.t - t))); c = o.d["calls"][i]; s = c["state"]; q = o.q[i]
    print(f"--- t {o.t[i]:.2f} robot {q.round(2)} cmd {o.cmd[i].round(2)} walkers {o.P[i].round(2).tolist()} tracks {[(x[0].round(2).tolist(), x[1].round(2).tolist(), x[3]) for x in c['tracks']]}")
    R, x0, y0 = 1.9, q[0], q[1]
    for y in np.arange(y0 + R, y0 - R - .01, -0.1):
        row = ""
        for x in np.arange(x0 - R, x0 + R + .01, 0.05):
            e = transform(I, np.array([[x, y, 0.0]]))[0]; a, b = int(np.floor((e[1] - c["origin"][1]) / .05)), int(np.floor((e[0] - c["origin"][0]) / .05))
            v = s[a, b] if 0 <= a < s.shape[0] and 0 <= b < s.shape[1] else 0
            dw = np.linalg.norm(o.P[i] - [x, y], axis=1); k = int(np.argmin(dw)); body = np.min(np.hypot(*(np.array([[np.cos(q[2]), np.sin(q[2])], [-np.sin(q[2]), np.cos(q[2])]]) @ (np.array([x, y]) - q[:2]) - D[:, :2]).T) - D[:, 2])
            row += "R" if body < 0 else ("w" if v >= 2 else str(k)) if dw[k] < .22 else "?" if v == 0 else "G" if v >= 2 else "."
        print(row)
