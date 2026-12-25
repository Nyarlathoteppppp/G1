import pickle, sys
import numpy as np
d = pickle.load(open(sys.argv[1], "rb")); lo, hi = float(sys.argv[2]), float(sys.argv[3])
print(d["seed"], d["result"]["collisions"], "fallen", d["result"]["fallen"])
C = d["calls"]
for n, c in enumerate(C):
    if not lo <= c["t"] <= hi: continue
    p = c["true"]; k = int(np.argmin([np.linalg.norm(w[0] - p[:2]) for w in c["walkers"]])); w = c["walkers"][k]
    m = min(c["moving"], key=lambda m: np.linalg.norm(m[0] - w[0]), default=None)
    seen = "NO TRACK     " if m is None or np.linalg.norm(m[0] - w[0]) > 0.9 else f"track v {m[1][0]:5.2f} {m[1][1]:5.2f}±{m[3]:.2f}"
    T = c["table"]; i = int(np.argmin(T[:, 3])); full = T[:, 9]; j = int(np.argmin(full)); sent = C[min(n + 1, len(C) - 1)]["sent"]
    line = w[0][0] if abs(w[1][1]) > abs(w[1][0]) else w[0][1]; off = (p[0] if abs(w[1][1]) > abs(w[1][0]) else p[1]) - line
    print(f"{c['t']:6.2f} off the line {off:5.2f} yaw {p[2]:5.2f} ahead {abs((w[0]-p[:2])@(w[1]/max(1e-6,np.linalg.norm(w[1])))):4.2f} {'coming' if (p[:2]-w[0])@w[1]>0 else 'leaving'} {seen} | limit {c['limit']:.2f} plan {T[i,0]:5.2f} {T[i,1]:5.2f} {T[i,2]:5.2f} sent {sent[0]:5.2f} {sent[1]:5.2f} {sent[2]:5.2f} score {T[i,3]:5.2f} goal {T[i,4]:5.2f} risk {T[i,9]:4.2f} | safest {T[j,0]:5.2f} {T[j,1]:5.2f} {T[j,2]:5.2f} score {T[j,3]:5.2f} risk {T[j,9]:4.2f} contact {c['contact']:4.2f}")
