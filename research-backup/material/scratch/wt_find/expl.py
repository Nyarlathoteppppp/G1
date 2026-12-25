"""Exploring phases of a recording: where the robot is and where the route ends (world frame)."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
f, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
d, rec = load(f); last = None; n = 0; walked = 0; pp = None
for r in rec:
    if not (t0 <= r["t"] <= t1): continue
    p = r["pose"]; walked += 0 if pp is None else np.hypot(*(p[:2] - pp[:2])); pp = p
    T = r.get("T_true_map"); e = None
    if r.get("path") is not None and T is not None and len(r["path"]):
        q = np.asarray(r["path"]); e = transform(T, np.c_[q[-1:], np.zeros(1)])[0, :2]
        L = np.linalg.norm(np.diff(q, axis=0), axis=1).sum()
    n += 1
    jump = e is not None and (last is None or np.linalg.norm(e - last) > 0.5)
    if n % 20 == 1 or jump:
        print(f"{r['t']:6.1f} {r['search']:10s} #{r['goal_id']} at ({p[0]:5.2f},{p[1]:5.2f},{p[2]:5.2f}) {r['mode']}/{r['note']} route " + ("none" if e is None else f"{L:4.1f} m to ({e[0]:5.2f},{e[1]:5.2f})") + (" <-- new" if jump else "") + f" walked {walked:.1f} replan {r['replan']} give_up {r['give_up']}")
    if e is not None: last = e
