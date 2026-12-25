"""show.py FILE FROM TO [N]: robot, nearest walker, its track, the chosen command and the best alternatives."""
import pickle, sys
import numpy as np
d = pickle.load(open(sys.argv[1], "rb")); lo, hi = float(sys.argv[2]), float(sys.argv[3]); n = int(sys.argv[4]) if len(sys.argv) > 4 else 3
print(d["seed"], d["result"])
for c in d["calls"]:
    if not lo <= c["t"] <= hi: continue
    p = c["true"]; k = int(np.argmin([np.linalg.norm(w[0] - p[:2]) for w in c["walkers"]])); w = c["walkers"][k]
    m = min(c["moving"], key=lambda m: np.linalg.norm(m[0] - w[0]), default=None)
    seen = "NO TRACK" if m is None or np.linalg.norm(m[0] - w[0]) > 0.9 else f"track err {m[0][0]-w[0][0]:5.2f} {m[0][1]-w[0][1]:5.2f} v {m[1][0]:5.2f} {m[1][1]:5.2f} r {m[2]:.2f} sv {m[3]:.2f}"
    print(f"{c['t']:6.2f} robot {p[0]:5.2f} {p[1]:5.2f} {p[2]:5.2f} v {c['velocity'][0]:5.2f} {c['velocity'][1]:5.2f} | walker_{k} {w[0][0]:5.2f} {w[0][1]:5.2f} vy {w[1][1]:4.1f} gap {np.linalg.norm(w[0]-p[:2]):4.2f} {seen} | limit {c['limit']:.2f} contact {c['contact']:4.2f} {c['mode']}")
    T = c["table"]
    if T is None or not len(T): continue
    i = np.argsort(T[:, 3])[:1]; j = np.argsort(T[:, 9] * 8 + 1.2 * T[:, 10])[:n]
    for tag, rows in (("chosen", i), ("least risk", j)):
        for r in rows: print(f"          {tag:10s} {T[r,0]:5.2f} {T[r,1]:5.2f} {T[r,2]:5.2f}  score {T[r,3]:6.2f} = goal {T[r,4]:5.2f} head {T[r,5]:4.2f} clear {T[r,6]:4.2f} miss {T[r,7]:4.2f} risk {T[r,9]:4.2f} (x8 = {8*T[r,9]:4.2f}) near {T[r,10]:4.2f}")
