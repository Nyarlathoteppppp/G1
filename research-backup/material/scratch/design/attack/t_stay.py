import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
for spec in sys.argv[1].split("|"):
    for k in range(3):
        s = S.on_line((4.0, 0.0), 4.0, 1.0, 4.0, 2.0 * k, 9, None); s["stay"] = True
        tr = []; r = lab.run(s, spec, seed=k, max_time=40, trace=tr)
        a = next((x["t"] for x in tr if x["mode"] == "arrived"), None)
        print(lab.show(r), "arrived at", a, flush=True)
