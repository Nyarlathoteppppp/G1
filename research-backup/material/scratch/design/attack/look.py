"""look.py scene seed spec lo hi step"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, numpy as np
scene, seed, spec, lo, hi, step = sys.argv[1], int(sys.argv[2]), sys.argv[3], float(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6])
from realtime.benchmarks import encounters as E
hall, people, start, goal = E.scenario(scene, seed); print("goal", goal, "start", start)
tr = []; r = lab.run(scene, spec, seed=seed, max_time=hi + .5, trace=tr); print(lab.show(r))
for x in [x for x in tr if lo <= x["t"] <= hi][::step]:
    q, v, o, c = x["q"], x["v"], x["out"], x["call"] or {}
    who = " ".join(f"({p[0]:5.2f},{p[1]:5.2f};{w[0]:5.2f},{w[1]:5.2f})" for p, w in x["people"])
    print(f"{x['t']:6.2f} robot {q[0]:5.2f} {q[1]:5.2f} {q[2]:5.2f} v {v[0]:5.2f} {v[1]:5.2f} | people {who} | limit {c.get('limit', np.nan):5.2f} cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} rel {x['released'][0]:5.2f} {x['released'][1]:5.2f} {x['released'][2]:5.2f} score {c.get('score', np.nan):6.2f} unav {c.get('unavoidable', np.nan):4.2f} {o.note} {x['mode']}")
