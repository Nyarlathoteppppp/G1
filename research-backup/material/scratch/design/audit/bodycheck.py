"""Open loop: the planar body of the bench follows the recorded commands; where is it against MuJoCo after 0.5, 1 and 1.5 s?"""
import sys
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
DT = 0.02
def step(q, v, c):
    aim = c * [0.98 if c[0] > 0 else 0.90, 0.77, 1.08]
    d = (aim - v) * (1 - np.exp(-DT / np.array([0.33, 0.33, 0.06]))); v = v + np.clip(d, *(np.array([[-1], [1]]) * np.array([0.85, 0.6, 8.0]) * DT))
    s, k = np.sin(q[2]), np.cos(q[2]); return q + DT * np.array([k * v[0] - s * v[1], s * v[0] + k * v[1], v[2]]), v
E = []
for f in sorted(glob.glob(A + "rec/*.pkl")):
    o = full(f); ex = np.array(o.d["executed"]); tr = o.d["trace"]
    end = o.contacts[0][0] - .2 if o.contacts and o.contacts[0][0] > 6.2 else o.t[-1] - 1.2
    for i in range(0, len(o.t), 3):
        t0 = o.t[i]
        if t0 < 6.6 or t0 + 1.6 > end: continue
        q = o.q[i].copy(); v = np.median(o.v[max(0, i - 4):i + 4], 0) if False else o.v[max(0, i - 7):i + 1].mean(0); v = np.array([v[0], v[1], o.v[i, 2]])
        for n in range(1, 76):
            t = t0 + (n - 1) * DT; k = np.searchsorted(ex[:, 0], t + 1e-9, "right") - 1; q, v = step(q, v, ex[k, 1:4])
            if n in (25, 50, 75):
                j = np.argmin(np.abs(o.t - (t0 + n * DT))); d = o.q[j, :2] - q[:2]; c, s = np.cos(o.q[i, 2]), np.sin(o.q[i, 2]); dyaw = (o.q[j, 2] - q[2] + np.pi) % (2 * np.pi) - np.pi
                k0 = np.searchsorted(ex[:, 0], t0 + 1e-9, "right") - 1
                move = np.linalg.norm(o.q[j, :2] - o.q[i, :2]); seg = ex[(ex[:, 0] >= t0) & (ex[:, 0] < t0 + n * DT), 1:3]; change = np.linalg.norm(seg - ex[k0, 1:3], axis=1).max() if len(seg) else 0
                E.append((n * DT, c * d[0] + s * d[1], -s * d[0] + c * d[1], dyaw, move, change, o.v[i, 0], np.hypot(*o.cmd[i, :2])))
E = np.array(E)
print("MuJoCo minus model, in the frame of the robot at the start: mean, std, 5 % and 95 %")
for h in (.5, 1.0, 1.5):
    for name, m in (("all", E[:, 5] > -1), ("command changes > 0.3 m/s", E[:, 5] > .3), ("steady", E[:, 5] < .1)):
        e = E[(np.abs(E[:, 0] - h) < .01) & m]
        print(f"{h:.1f} s {name:27s} n {len(e):5d} | ahead {e[:, 1].mean():6.3f} {e[:, 1].std():.3f} {np.percentile(e[:, 1], [5, 95]).round(2)} | left {e[:, 2].mean():6.3f} {e[:, 2].std():.3f} {np.percentile(e[:, 2], [5, 95]).round(2)} | yaw {e[:, 3].mean():6.3f} {e[:, 3].std():.3f} | moved {e[:, 4].mean():.2f}")
