"""flips.py ROOT-spec SCENE SEEDS spec...: how restless the commands are: changes between two plans"""
import sys, json
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/ped")
import variants as V
from realtime.benchmarks import encounters as E
scene, seeds = sys.argv[1], [int(k) for k in sys.argv[2].split(",")]
for spec in sys.argv[3:]:
    side = drop = n = 0; t = []; low = []
    for s in seeds:
        tr = []; r = E.run(scene, s, V.make("" if spec == "-" else spec), trace=tr); c = np.array([x["out"].command for x in tr]); near = np.array([len(x["tracks"]) > 0 for x in tr])
        d = np.diff(c, axis=0); m = near[1:]
        side += int(((c[1:, 1] * c[:-1, 1] < 0) & (np.abs(d[:, 1]) > .3) & m).sum()); drop += int(((d[:, 0] < -.25) & m).sum()); n += int(m.sum()); t.append(r["time_s"]); low += r.get("meetings", [r["gap_m"]])
    print(f"{spec:40s} plans with people {n}, side changes {side}, sudden brakes {drop} | time {np.mean(t):.1f} | gaps P5/P50 {np.percentile(low, 5):.2f} {np.median(low):.2f} min {min(low):.2f}", flush=True)
