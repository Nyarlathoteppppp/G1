import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
d, rec = load("/tmp/claude-0/s/952302915169/scratchpad/wt_find/new9.pkl")
for t in (53.2, 55.3, 57.4, 57.5, 61.5, 65.5, 69.5, 75.4, 81.0):
    r = min((r for r in rec if "local" in r), key=lambda r: abs(r["t"] - t)); v = view(r)
    q = r["q"]
    print(f"t={r['t']:.1f} true {np.round(r['pose'],2)} goal {r['goal']} esdf at robot {float(sample(v.esdf, v, q[:2])):.2f}")
    print("   clearance over world yaw where the robot is:", " ".join(f"{np.degrees(w):.0f}:{clearance(v, q[0], q[1], q[2] - r['pose'][2] + w):.2f}" for w in np.arange(0.4, 3.3, 0.2)))
    g = r["goal"]
    if g and g[2] is not None:
        gx, gy, off = world_to_odom(r, g[0], g[1])
        print("   clearance over world yaw at the goal:       ", " ".join(f"{np.degrees(w):.0f}:{clearance(v, gx, gy, off + w):.2f}" for w in np.arange(0.4, 3.3, 0.2)))
