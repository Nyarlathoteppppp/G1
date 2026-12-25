import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from gaps import wander, KIND
from duo import hull_open
rng = np.random.default_rng(11); ppl = [wander(rng, 45.0, **KIND["mixed"]) for _ in range(2)]
D = [np.linalg.norm(ppl[0].at(t) - ppl[1].at(t)) for t in np.arange(1.6, 45, 0.1)]
print("closest approach of the two centres", round(min(D), 2), "overlapping (d<0.44) in", sum(d < 0.44 for d in D), "scans; at", [round(1.6 + 0.1 * i, 1) for i, d in enumerate(D) if d < 0.44][:60])
for t in np.arange(36.4, 38.8, 0.2): print(round(t, 1), np.round(ppl[0].at(t), 2), np.round(ppl[1].at(t), 2), "distance", round(float(np.linalg.norm(ppl[0].at(t) - ppl[1].at(t))), 2))
