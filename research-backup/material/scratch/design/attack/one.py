import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
# one.py 'S.corridor(1.2,0)' SPEC LO HI STEP [who]
tr = []; r = lab.run(eval(sys.argv[1]), sys.argv[2], trace=tr, max_time=float(sys.argv[4]) + 0.2 if len(sys.argv) > 7 else 60); print(lab.show(r))
lab.brief(tr, int(sys.argv[6]) if len(sys.argv) > 6 else 0, float(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5]))
