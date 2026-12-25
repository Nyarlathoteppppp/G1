"""one.py FILE T_START T_END OPT NOISES: the plane from a recorded state, commands side by side"""
import sys
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
import bench2 as B2, replay_lib as RL
o = full(sys.argv[1]); t0, t1 = float(sys.argv[2]), float(sys.argv[3]); opt = {"bench": B2.BENCH, "full": B2.FULL}[sys.argv[4]]; k = int(np.argmin(np.abs(o.t - t0)))
runs = []
for z in range(int(sys.argv[5])):
    tr = []; r = B2.run("crossing", o.seed, opt, noise=100 + z, init=RL.init(o, k), until=t1, trace=tr); runs.append(tr); print("noise", z, "body gap", r["body"], "disc", r["disc"])
for i in range(k, len(o.t)):
    if o.t[i] > t1: break
    row = f"{o.t[i]:6.2f} full at {o.q[i][0]:5.2f} {o.q[i][1]:5.2f} {o.q[i][2]:5.2f} cmd {o.cmd[i][0]:5.2f} {o.cmd[i][1]:5.2f} {o.cmd[i][2]:5.2f}"
    for tr in runs:
        j = int(np.argmin([abs(x["t"] - o.t[i]) for x in tr])); x = tr[j]; row += f" || {x['q'][0]:5.2f} {x['q'][1]:5.2f} {x['q'][2]:5.2f} cmd {x['out'].command[0]:5.2f} {x['out'].command[1]:5.2f} {x['out'].command[2]:5.2f}"
    print(row)
