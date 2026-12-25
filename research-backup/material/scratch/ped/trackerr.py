import pickle, sys, numpy as np
d = pickle.load(open(sys.argv[1], "rb")); lo, hi, who = float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
for c in d["calls"]:
    if not lo <= c["t"] <= hi: continue
    w, wv = c["walkers"][who]; p = c["true"]; e = c["pose"]
    m = min(c["moving"], key=lambda m: np.linalg.norm(m[0] - w), default=None)
    rel = w - p[:2]; tan = [np.arctan2(*(np.array([7.0, s]) - p[:2])[::-1]) for s in (-3.2, 3.2)]; b = np.arctan2(rel[1], rel[0])
    for s, a in zip((-3.2, 3.2), tan):
        dp = np.linalg.norm(np.array([7.0, s]) - p[:2])
        if abs(b - a) < 0.5: edge = (abs(b - a) - np.arcsin(0.25 / dp)) * np.linalg.norm(rel); break
    else: edge = 9
    if m is None: print(f"{c['t']:.2f} no track"); continue
    print(f"{c['t']:.2f} robot ({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) v {np.round(c['vtrue'],2)} person ({w[0]:.2f},{w[1]:.2f}) v {wv[1]:.1f} dist {np.linalg.norm(rel):.2f} middle beyond the shadow edge {edge:5.2f} | pos err {m[0][0]-w[0]:5.2f} {m[0][1]-w[1]:5.2f} v {m[1][0]:5.2f} {m[1][1]:5.2f} r {m[2]:.2f} s {m[3]:.2f}")
