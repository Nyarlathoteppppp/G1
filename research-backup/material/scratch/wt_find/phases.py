"""Time budget per goal of a recording: phases.py FILE.pkl"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
import collections
for f in sys.argv[1:]:
    d, rec = load(f)
    print("==", f, {k: d["row"][k] for k in ("success", "duration_s", "path_m", "min_clearance_m", "collisions")})
    groups = []
    for r in rec:
        k = (r["search"], r["goal_id"])
        if not groups or groups[-1][0] != k: groups.append((k, []))
        groups[-1][1].append(r)
    total = collections.Counter()
    for k, rs in groups:
        if len(rs) < 3: continue
        c = collections.Counter()
        for r in rs: c[(r["mode"], r["note"]) if r["mode"] not in ("goto", "explore") or r["note"] else (r["mode"], "")] += 0.1
        p = np.array([r["pose"] for r in rs]); L = np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum(); D = np.linalg.norm(p[-1, :2] - p[0, :2])
        still = sum(1 for r in rs if abs(r["cmd"][0]) < .05 and abs(r["cmd"][1]) < .05) * 0.1
        for a, b in c.items(): total[a] += b
        print(f"{rs[0]['t']:6.1f}-{rs[-1]['t']:6.1f} {len(rs)*0.1:5.1f}s {str(k[0]):11s} #{str(k[1]):3s} goal {rs[-1]['goal']} from ({p[0,0]:.2f},{p[0,1]:.2f},{p[0,2]:.2f}) to ({p[-1,0]:.2f},{p[-1,1]:.2f},{p[-1,2]:.2f}) walked {L:.1f} net {D:.1f} still {still:.0f}s | " + ", ".join(f"{a[0]}/{a[1]} {b:.1f}" for a, b in c.items()))
    print("   total", {f"{a[0]}/{a[1]}": round(b, 1) for a, b in total.most_common()})
