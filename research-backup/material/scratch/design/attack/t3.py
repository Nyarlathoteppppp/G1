import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
scene, spec, lo, hi, step = eval(sys.argv[1]), sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5])
seed = int(sys.argv[6]) if len(sys.argv) > 6 else 0
tr = []; r = lab.run(scene, spec, seed=seed, max_time=hi + .3, trace=tr); print(lab.show(r))
for x in [x for x in tr if lo <= x["t"] <= hi][::step]:
    q, v, o, c = x["q"], x["v"], x["out"], x["call"] or {}
    who = " ".join(f"({p[0]-q[0]:5.2f},{p[1]-q[1]:5.2f})" for p, w in x["people"])
    print(f"{x['t']:6.2f} robot {q[0]:5.2f} {q[1]:5.2f} {q[2]:5.2f} v {v[0]:5.2f} {v[1]:5.2f} | people rel {who} tracks {len(x['tracks'])} | limit {c.get('limit', np.nan):5.2f} cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} rel {x['released'][0]:5.2f} {x['released'][1]:5.2f} {x['released'][2]:5.2f} score {c.get('score', np.nan):6.2f} {o.note} {x['mode']}")
