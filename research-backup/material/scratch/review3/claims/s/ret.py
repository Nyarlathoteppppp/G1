"""ret.py SCENE VARIANT TURN FIRST N: planar bench with another duration of the turn"""
import sys, time, json, numpy as np
from realtime.benchmarks import encounters as E
from realtime.navigation import navigator as N
scene, v, turn, first, n = sys.argv[1], sys.argv[2], float(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]); E.TURN = turn
def config():
    c = N.NavigatorConfig()
    if v == "off": c.local.p_turn = 0.0
    elif v != "final":
        for kv in v.split(","): k, x = kv.split(":"); setattr(c.local, k, float(x))
    return c
if v == "off": N.Gaits.update = lambda self, tracks: [np.array(k.velocity, float) for k in tracks]
t0 = time.time(); rows = []
for s in range(first, first + n):
    r = E.run(scene, s, config); rows.append(r)
    with open(f"/tmp/claude-0/s/952302915169/scratchpad/review3/claims/s/ret_{scene}_{v.replace(':','')}_{turn}.jsonl", "a") as f: f.write(json.dumps(r) + "\n")
print(v, turn, json.dumps(E.summary(rows)), f"{time.time()-t0:.0f} s", flush=True)
