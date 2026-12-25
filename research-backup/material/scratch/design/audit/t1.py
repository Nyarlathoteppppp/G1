import sys, time, json
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
import bench2 as B2
from realtime.benchmarks import encounters as E
# 1. effective delays of the original: when does a command that is planned at t begin to act, floats included
DT = 0.02; late = []
for n in range(400, 4000):
    t = n * DT
    if n % 5 != 3: continue
    stamp = t + E.SENT - DT; m = n
    while not stamp <= m * DT: m += 1
    late.append(m - n)
print("original bench: a command from the gate at step n is obeyed from step n+k on, k =", np.unique(late, return_counts=True), "-> it acts on the motion that begins", [(k - 1) * DT for k in np.unique(late)], "s after the state it was made from")
age = []
for n in range(400, 4000):
    if n % 5 != 3: continue
    t = n * DT; s = (n // 5) * 5 * DT
    age.append(t - s if s + E.SEEN <= t else t - s + 0.1)
print("age of the view at the plan", np.unique(np.round(age, 3)))
t0 = time.time()
for s in (1009, 1032, 1034, 1000):
    a = B2.run("crossing", s); print(s, a["mode"], a["time_s"], a["path_m"], "disc", a["disc"], "body", a["body"], "at", a["t_body"], round(time.time() - t0, 1))
