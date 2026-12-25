"""Time between the last sudden change of a person's motion (turn round, first step) and the contact with the robot."""
import json, glob, numpy as np
P = "/tmp/claude-0/s/952302915169/scratchpad/ped/"
def changes(who):        # walker_0: starts 4.5, turns every 8.4 s; walker_2: starts 11, every 7 s
    return np.r_[4.5 + 8.4 * np.arange(30)] if who == 0 else np.r_[11.0 + 7.0 * np.arange(30)]
rows = []
for f in sorted(glob.glob(P + "full/*crossing*.txt")) + ["OLD"]:
    if f == "OLD":
        for s, t, w in ((1009, 8.14, 0), (1014, 23.02, 0), (1031, 20.8, 2), (1033, 24.023, 0), (1036, 24.657, 0), (1038, 20.445, 2), (1029, 5.64, 0), (1031, 5.652, 0)): rows.append(("first test", s, t, w))
        continue
    for l in open(f):
        r = json.loads(l)
        for c in r.get("collisions", []) or []: rows.append(("blind fix", r["seed"], c["t"], int(c["what"][-1])))
for f in ("e_base_1000.jsonl", "b0_crossing.jsonl"):
    for l in open(P + f):
        r = json.loads(l)
        for c in r["contacts"]: rows.append(("planar", r["seed"], c["t"], c["who"]))
d = {}
for n, s, t, w in rows:
    if t < 6.6: continue
    dt = t - changes(w)[changes(w) <= t].max(); d.setdefault(n, []).append(round(dt, 2))
for n, v in d.items(): print(n, len(v), "contacts; seconds since the person turned or set off:", sorted(v))
print("share of a leg that lies in 1.6-3.5 s after the change: walker_0 %.2f, walker_2 %.2f" % (1.9 / 8.4, 1.9 / 7))
