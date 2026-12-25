import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
d, rec = load(sys.argv[1]); t0, t1 = float(sys.argv[2]), float(sys.argv[3])
last = None
for r in rec:
    if "local" not in r or not t0 <= r["t"] <= t1 or r["T_true_map"] is None: continue
    p = r["path"]
    end = None if p is None else tuple(np.round(transform(r["T_true_map"], np.array([[*p[-1], 0.0]]))[0, :2], 1))
    L = None if p is None else round(float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()), 1)
    if end != last:
        print(f"t={r['t']:.1f} {r['search']} #{r['goal_id']} at ({r['pose'][0]:.2f},{r['pose'][1]:.2f}) path end {end} length {L} replan {r['replan']} give_up {r['give_up']} {r['mode']} {r['note']}"); last = end
