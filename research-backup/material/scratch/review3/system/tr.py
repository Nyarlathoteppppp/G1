"""tr.py SCENARIO FROM TO STEP: prints a trace of one run"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
from realtime import _core
import pickle
k, lo, hi, st = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
w, a = S[k](); a["max_time"] = min(a.get("max_time", 60.0), hi + 0.5)
tr, snap = [], {}
def hook(t, body, view, nav, out):
    for q in map(float, sys.argv[5:]):
        if abs(t - q) < 0.05 and q not in snap:
            snap[q] = dict(state=view.state.copy(), esdf=view.esdf.copy(), origin=view.grid_origin.copy(), q=body.q.copy(), path=None if nav.guidance.path is None else np.array(nav.guidance.path), blind=np.array(view.blind))
r = run(w, trace=tr, hook=hook, **a); show(k, r); print(r["modes"], r["local_ms_p50_p99"])
for c in tr[::st]:
    if lo <= c["t"] <= hi:
        men = " ".join(f"({p[0]:5.2f},{p[1]:5.2f})" for p, v in c["men"]); tk = " ".join(f"#{i}{'w' if wk else '-'}({p[0]:.2f},{p[1]:.2f} v {v[0]:.2f},{v[1]:.2f} r {ra:.2f} h{h})" for i, p, v, ra, h, wk in c["tracks"])
        print(f"{c['t']:5.1f} at {c['q'][0]:5.2f} {c['q'][1]:5.2f} {c['q'][2]:5.2f} v {c['v'][0]:5.2f} {c['v'][1]:5.2f} cmd {c['cmd'][0]:5.2f} {c['cmd'][1]:5.2f} {c['cmd'][2]:5.2f} rel {c['rel'][0]:5.2f} {c['rel'][1]:5.2f} {c['rel'][2]:5.2f} lim {c['limit']:4.2f} {c['mode']:8s} {c['note'][:26]:26s} {','.join(c['why'])[:40]:20s} men {men} | {tk}")
if snap: pickle.dump(snap, open(f"/tmp/claude-0/s/952302915169/scratchpad/review3/system/snap_{k}.pkl", "wb"))
