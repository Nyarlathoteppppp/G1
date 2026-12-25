import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L, importlib.util
spec = importlib.util.spec_from_file_location("follow", "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x/follow.py")
src = open(spec.origin).read().split("hall = ")[0]; exec(src)
hall = L.Hall((-6.0, -8.0, 16.0, 8.0))
keep, seed = float(sys.argv[1]), int(sys.argv[2])
def conf():
    c = L.NavigatorConfig()
    for a in sys.argv[3:]:
        k, v = a.split("="); setattr(c.local, k, float(v))
    return c
r = L.go(hall, [Follower(keep)], (0.0, 0.0, 0.0), (10.0, 0.0), max_time=80.0, seed=seed, config=conf)
print({k: r[k] for k in ("mode", "took", "path_m", "stood", "aside", "gap_m")})
for k, x in enumerate(r["trace"]):
    if k % 10 == 0:
        p, v = x["people"][0]; q = x["q"]
        print("t %5.1f robot %5.2f %5.2f yaw %5.2f | cmd %5.2f %5.2f %5.2f | he %5.2f %5.2f v %5.2f %5.2f dist %4.2f %s %s" % (r["t"][k], *q, *x["out"].command, *p, *v, np.linalg.norm(p - q[:2]), x["out"].mode.value, x["out"].note))
