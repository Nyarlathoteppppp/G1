import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
for spec, k, lo, hi in (("draft", 1, 14.0, 21.0), ("design", 1, 14.0, 21.0)):
    tr = []; r = lab.run(S.on_line((4.0, 0.0), 4.0, 1.0, 4.0, 2.0 * k, 9, 1.5708), spec, seed=k, max_time=hi + .3, trace=tr); print(lab.show(r))
    for x in [x for x in tr if lo <= x["t"] <= hi][::2]:
        q, p, v, o, c = x["q"], x["people"][0][0], x["people"][0][1], x["out"], x["call"] or {}
        print(f"{x['t']:6.2f} robot {q[0]:5.2f} {q[1]:5.2f} {q[2]:5.2f} v {x['v'][0]:5.2f} {x['v'][1]:5.2f} | person {p[1]-q[1]:5.2f} m along its line, off {q[0]-p[0]:5.2f}, v {v[1]:5.2f} | limit {c.get('limit', np.nan):4.2f} cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} released {x['released'][0]:5.2f} {x['released'][1]:5.2f} {x['released'][2]:5.2f} score {c.get('score', np.nan):6.2f} unav {c.get('unavoidable', np.nan):4.2f} {o.note} {x['mode']}")
