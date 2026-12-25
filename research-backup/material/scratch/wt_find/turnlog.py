"""Last turns of a recording: what the supervisor sees. turnlog.py FILE T0 T1"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
d, rec = load(sys.argv[1]); t0, t1 = float(sys.argv[2]), float(sys.argv[3]); last = None; tl = -9
for r in rec:
    if not (t0 <= r["t"] <= t1) or r["goal"] is None: continue
    g = r["goal"]; p = r["pose"]; dist = np.hypot(p[0] - g[0], p[1] - g[1]); left = None if g[2] is None else float(wrap(g[2] - p[2]))
    k = (r["mode"], r["note"], r["recoveries"], r["goal_id"])
    if k != last or r["t"] - tl > 1.95:
        last, tl = k, r["t"]
        print(f"{r['t']:6.1f} #{r['goal_id']} dist {dist:.2f} left {left:5.2f} yaw {p[2]:5.2f} {r['mode']}/{r['note']} cmd {np.round(r['cmd'], 2)} rel {None if r['released'] is None else np.round(r['released'], 2)} clear {r['clear']:.2f} best {r['best']:.2f} since {r['t'] - r['best_t']:.1f} rec {r['recoveries']} {r['reasons']}")
