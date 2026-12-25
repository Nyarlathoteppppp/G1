"""Room at every goal of the recorded runs, and how long the last turn took."""
import sys, glob; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
for f in sys.argv[1:]:
    d, rec = load(f); rows = [r for r in rec if "local" in r and r["goal_map"] is not None]
    seen = {}
    for r in rows: seen.setdefault(r["goal_id"], []).append(r)
    print(f.split("/")[-1], d["row"]["success"], d["row"]["duration_s"])
    for g, rs in seen.items():
        r = rs[-1]; v = view(r); T = inv(r["T_map_odom"]); p = transform(T, np.array([[r["goal_map"][0], r["goal_map"][1], 0.0]]))[0, :2]
        room = float(sample(v.esdf, v, p)); turn = sum(x["note"] == "final turn" for x in rs) / 10
        flips = sum(a["note"] == "final turn" and b["note"] != "final turn" and b["mode"] == "goto" for a, b in zip(rs, rs[1:]))
        print(f"   #{g} {r['search']:11s} room at the goal {room:.2f} m, {len(rs) / 10:5.1f} s, last turn {turn:4.1f} s, left it {flips} times, ends {r['mode']}")
