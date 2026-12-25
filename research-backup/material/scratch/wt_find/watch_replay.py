"""When would a watch on the last turn (0.2 rad closer within 6 s, otherwise a recovery) have fired in the recorded runs?"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
for f in sys.argv[1:]:
    d, rec = load(f); gid = None; fired = []; worst = {}; way = np.inf
    for r in rec:
        if r["goal"] is None or r["goal"][2] is None: continue
        if r["goal_id"] != gid or r["mode"] == "recovery": gid, best, t_best = r["goal_id"], np.inf, r["t"]
        if r["note"] == "final turn":
            left = abs(float(wrap(r["goal"][2] - r["pose"][2])))
            if left < best - 0.2: best, t_best = left, r["t"]
            w = r["t"] - t_best
            worst[gid] = max(worst.get(gid, 0), w)
            if w > 6.0: fired.append((round(r["t"], 1), gid)); best, t_best = np.inf, r["t"]
        elif r["mode"] == "goto" and np.hypot(*(np.array(r["goal"][:2]) - r["pose"][:2])) > 0.6: t_best = r["t"]
    w = np.array(sorted(worst.values(), reverse=True))
    print(f"{f.split('/')[-1]:16s} {len(w)} last turns, longest time without 0.2 rad of progress {np.round(w[:6], 1)} s; the watch fires {len(fired)} times {fired[:8]}")
