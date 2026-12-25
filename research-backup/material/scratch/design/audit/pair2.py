import json
import numpy as np
S = "/tmp/claude-0/s/952302915169/scratchpad/"
new = {}
for l in open(S + "ped/full/blind_crossing_1000.txt"):
    if l.startswith("{") and '"seed"' in l:
        r = json.loads(l); new[r["seed"]] = r
bench = {}
for l in open(S + "ped/e_base_1000.jsonl"):
    r = json.loads(l); bench[r["seed"]] = r
ok = [s for s in sorted(new) if new[s]["mode"] == "arrived" and bench[s]["mode"] == "arrived"]
ta, tb = np.array([new[s]["time_s"] for s in ok]), np.array([bench[s]["time_s"] for s in ok])
pa, pb = np.array([new[s]["path_m"] for s in ok]), np.array([bench[s]["path_m"] for s in ok])
print("n", len(ok), "time full-without-defect sum", ta.sum(), "median", np.median(ta), "bench", tb.sum(), np.median(tb), "walking-time ratio", ((ta - 6.2).sum() / (tb - 6.2).sum()).round(3))
print("path", pa.sum().round(1), pb.sum().round(1), (pa.sum() / pb.sum()).round(3), "mean speed after release", (pa.sum() / (ta - 6.2).sum()).round(3), (pb.sum() / (tb - 6.2).sum()).round(3))
d = ta - tb
for s, x in sorted(zip(ok, d), key=lambda k: -k[1])[:14]: print(s, new[s]["start"], "full", new[s]["time_s"], new[s]["path_m"], "stand", new[s]["standing_s"], "bench", bench[s]["time_s"], bench[s]["path_m"], "diff", round(x, 1))
print("standing", sum(new[s]["standing_s"] for s in new))
free = [s for s in ok if new[s]["min_pedestrian_gap_m"] > 1.2 and new[s]["standing_s"] < 1.6]
print("runs without encounter", [(s, new[s]["time_s"], bench[s]["time_s"], new[s]["path_m"], bench[s]["path_m"], new[s]["standing_s"]) for s in free])
