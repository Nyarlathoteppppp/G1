"""line.py FILE FROM TO [STEP]: one line per planning call of a recorded full run"""
import sys
from common import *
o = full(sys.argv[1]); lo, hi, st = float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]) if len(sys.argv) > 4 else 1
print(o.seed, o.result)
G = {round(g[0], 3): g for g in o.d["gate"]}; gt = np.array([g[0] for g in o.d["gate"]])
for i in [i for i in range(len(o.t)) if lo <= o.t[i] <= hi][::st]:
    c = o.d["calls"][i]; q = o.q[i]; k = int(np.argmin(np.linalg.norm(o.P[i] - q[:2], axis=1))); p, v = o.P[i, k], o.V[i, k]; u = v / max(1e-6, np.linalg.norm(v)); rel = q[:2] - p
    tk = min((x for x in c["tracks"] if x[0] is not None), key=lambda x: np.linalg.norm(x[0] - p), default=None)
    seen = "NO TRACK      " if tk is None or np.linalg.norm(tk[0] - p) > .9 else f"tr {tk[1][0]:5.2f} {tk[1][1]:5.2f} h{tk[3]:<3d}"
    j = np.searchsorted(gt, o.t[i] + .03); g = o.d["gate"][min(j, len(gt) - 1)]
    bg = body_gap(o.q[i:i + 1], o.P[i:i + 1, k], o.v[i:i + 1])[0]
    print(f"{o.t[i]:6.2f} at {q[0]:5.2f} {q[1]:5.2f} {q[2]:5.2f} v {o.v[i][0]:5.2f} {o.v[i][1]:5.2f} | w{k} {'ahead' if rel @ u > 0 else 'past '} {abs(rel @ u):4.2f} off {rel @ np.array([-u[1], u[0]]):5.2f} gap {bg:5.2f} {seen} | cmd {o.cmd[i][0]:5.2f} {o.cmd[i][1]:5.2f} {o.cmd[i][2]:5.2f} lim {o.limit[i]:.2f} ttc {c['ttc']:.2f} clr {c['clear']:5.2f} adm {c['adm']} {o.mode[i]:8s} {o.note[i]} | gate {g[3]:5.2f} {g[4]:5.2f} {g[5]:5.2f} {','.join(g[2])}")
