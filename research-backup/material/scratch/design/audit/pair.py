import json, glob
import numpy as np
S = "/tmp/claude-0/s/952302915169/scratchpad/"
full = {}
for f in sorted(glob.glob(S + "final/r2/loop_crossing_*.txt")):
    for l in open(f):
        l = l.strip()
        if l.startswith("{") and '"seed"' in l:
            r = json.loads(l); full[r["seed"]] = r
new = {}
for l in open(S + "ped/full/blind_crossing_1000.txt"):
    if l.startswith("{") and '"seed"' in l:
        r = json.loads(l); new[r["seed"]] = r
bench = {}
for l in open(S + "ped/e_base_1000.jsonl"):
    r = json.loads(l); bench[r["seed"]] = r
print("seed start | full t path stand gap coll | noblind t path stand gap coll | bench t path gap contacts")
for s in sorted(full):
    a, b, n = full[s], bench.get(s), new.get(s)
    c = [(x["t"], x["what"][-1], x["approach"]) for x in a["collisions"]]
    nn = "" if n is None else f"{n['time_s']:5.1f} {n['path_m']:5.2f} {n['standing_s']:4.1f} {n['min_pedestrian_gap_m']:5.3f} {[(x['t'], x['what'][-1], x['approach']) for x in n['collisions']] or ''}"
    print(f"{s} {a['start'][0]:5.2f} {a['start'][1]:5.2f} {a['start'][2]:5.2f} | {a['time_s']:5.1f} {a['path_m']:5.2f} {a['standing_s']:4.1f} {a['min_pedestrian_gap_m']:5.3f} {c or ''} {'FELL' if a['fallen'] else ''} | {nn} | {b['time_s']:5.1f} {b['path_m']:5.2f} {b['gap_m']:5.3f} {[(x['t'], x['who'], x['approach'], x['allowed']) for x in b['contacts']] or ''}")
A = [full[s] for s in sorted(full)]; B = [bench[s] for s in sorted(full)]
ok = [i for i in range(len(A)) if A[i]["mode"] == "arrived" and B[i]["mode"] == "arrived"]
print("n both arrived", len(ok))
ta, tb = np.array([A[i]["time_s"] for i in ok]), np.array([B[i]["time_s"] for i in ok])
pa, pb = np.array([A[i]["path_m"] for i in ok]), np.array([B[i]["path_m"] for i in ok])
print("time full", np.percentile(ta, [25, 50, 75, 95]), "sum", ta.sum(), "bench", np.percentile(tb, [25, 50, 75, 95]), "sum", tb.sum(), "ratio of walking time after 6.2", (ta - 6.2).sum() / (tb - 6.2).sum())
print("path full", np.percentile(pa, [25, 50, 75, 95]), pa.sum(), "bench", np.percentile(pb, [25, 50, 75, 95]), pb.sum(), pa.sum() / pb.sum())
print("mean speed full", pa.sum() / (ta - 6.2).sum(), "bench", pb.sum() / (tb - 6.2).sum())
