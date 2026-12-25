import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
w = 0.8; hall = L.Hall((-6.0, -8.0, 16.0, 8.0), boxes=[(5.0, -8.0, 5.15, -w / 2, 2), (5.0, w / 2, 5.15, 8.0, 2)])
def conf():
    c = L.NavigatorConfig()
    for a in sys.argv[2:]:
        k, v = a.split("="); setattr(c.local, k, float(v))
    return c
r = L.go(hall, [L.line((-1.5, 0.0), (1, 0), 0.45, t0=0.8)], (0.0, 0.0, 0.0), (10.0, 0.0), max_time=90.0, config=conf, seed=int(sys.argv[1]))
print({k: r[k] for k in ("mode", "took", "path_m", "stood", "aside", "gap_m")})
for k, x in enumerate(r["trace"]):
    if k % 10 == 0:
        p, v = x["people"][0]; q = x["q"]; o = x["out"]
        print("t %5.1f robot %5.2f %5.2f yaw %5.2f | cmd %5.2f %5.2f %5.2f lim %4.2f | he %5.2f %5.2f dist %4.2f | %s %s" % (r["t"][k], *q, *o.command, o.speed_limit, *p, np.linalg.norm(p - q[:2]), o.mode.value, o.note))
