import numpy as np
from common import *
B = {o.seed: o for o in bench(np.load(A + "bench_1000.npy", allow_pickle=True).item())}
tot = 0; near = 0
for s, o in B.items():
    p = o.P[:, 1]; still = np.r_[False, np.linalg.norm(np.diff(p, axis=0), axis=1) < 1e-6] & (o.t > 6.2)
    if still.sum() > 3: print(s, "walker_1 stands because of the robot for", round(still.sum() * .1, 1), "s, from", o.t[still][0], "to", o.t[still][-1], "run ends", o.t[-1], o.result["mode"])
    tot += still.sum() * .1
print("sum", tot)
o = B[1010]
for i in range(0, len(o.t), 12):
    if 24 < o.t[i] < 60: print(o.t[i].round(2), "q", o.q[i].round(2), "w1", o.P[i, 1].round(2), "moved", np.linalg.norm(o.P[i, 1] - o.P[i - 1, 1]).round(3), "cmd", o.cmd[i].round(2), "v", o.v[i].round(2), o.mode[i], o.note[i])
