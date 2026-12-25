import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
from replay import *
d, rec = load(sys.argv[1])
for t in map(float, sys.argv[2].split(",")):
    r = min((r for r in rec if "local" in r), key=lambda r: abs(r["t"] - t))
    p = r["path"]
    w = transform(r["T_true_map"], np.column_stack([p, np.zeros(len(p))]))[:, :2]
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(w, axis=0), axis=1))])
    q = [tuple(np.round([np.interp(v, s, w[:, 0]), np.interp(v, s, w[:, 1])], 1).tolist()) for v in np.arange(0, s[-1] + 0.99, 1.0)]
    print(f"t={r['t']:.1f} at ({r['pose'][0]:.2f},{r['pose'][1]:.2f},{r['pose'][2]:.2f}) path of {s[-1]:.1f} m, planned at {r['gt']:.1f}:", q)
