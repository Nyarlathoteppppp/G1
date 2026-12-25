"""What the planner chose in the recorded stalls, by the clearance at the robot."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from collections import Counter
for f, t0, t1 in (("b_moved8.pkl", 108, 167), ("b_new2.pkl", 60, 131), ("new9.pkl", 57.5, 183.4)):
    d, rec = load("/tmp/claude-0/s/952302915169/scratchpad/wt_find/" + f)
    rows = [r for r in rec if "local" in r and t0 <= r["t"] <= t1]
    n, c0s, kinds, blocked = 0, [], Counter(), 0
    for r in rows:
        v = view(r); q = r["q"]; c0 = clearance(v, *q)
        cmd = r["cmd"] + r["bias"] * bool(np.any(r["cmd"]))
        kind = "stand" if not np.any(r["cmd"]) else "back" if cmd[0] < -0.05 else "step" if np.hypot(*cmd[:2]) > 0.05 else "turn"
        z = "touch" if c0 <= 0 else "<0.03" if c0 < 0.03 else "0.03-0.0375" if c0 < 0.0375 else ">=0.0375"
        kinds[(z, kind)] += 1; c0s.append(c0); blocked += "turn_blocked" in r["reasons"]
    print(f, f"{t0}-{t1} s, {len(rows)} control steps, clearance quartiles {np.round(np.percentile(c0s, [5, 25, 50, 75, 95]), 3)}, turn blocked by the safety gate in {blocked}")
    for z in ("touch", "<0.03", "0.03-0.0375", ">=0.0375"):
        tot = sum(k for (a, b), k in kinds.items() if a == z)
        print(f"   {z:12s} {tot:5d} steps:", {b: k for (a, b), k in sorted(kinds.items()) if a == z})
