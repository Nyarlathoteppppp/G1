"""What different alarm rules would have said on the recorded traces. Scratch only."""
import json, sys
import numpy as np
RULES = {"settled 3s": (3.0, True, 5.0), "settled 2.5s": (2.5, True, 5.0), "any 3s 10s": (3.0, False, 10.0), "any 2.5s 10s": (2.5, False, 10.0)}
def alarms(trace, sig, need, after):
    since, warned, out, was = None, False, [], None
    for x in trace:
        t, L, h, d, s, e, lost, n, armed, settled = x[:10]
        rot, ms = np.linalg.norm(d[:3]), abs(d[6])
        u = np.array(d[:3]) / max(rot, 1e-9); srot = np.linalg.norm(np.array(s[:3]) * u)
        ease = 0.7 if since is not None else 1.0
        over = rot > ease * max(0.3, sig * srot) or ms > ease * max(5.0, sig * s[6])
        if need and not armed and not lost:
            over = since is not None
        over = over or lost
        if not over: since, warned = None, False; continue
        since = t if since is None else since
        if not warned and t - since >= after: warned = True; out.append((t, "lost" if lost else f"{rot:.2f}deg/{ms:.1f}ms"))
    return out
for line in open(sys.argv[1] if len(sys.argv) > 1 else "traces.jsonl"):
    r = json.loads(line)
    T = r["trace"]
    armed = next((x[0] for x in T if x[8]), None)
    worst = max(((np.linalg.norm(x[3][:3]), abs(x[3][6]), x[0]) for x in T if x[8]), key=lambda q: max(q[0] / 0.3, q[1] / 5), default=None)
    print(f"{r['data']} {r['name']:42s} knock {r['knock']} settled at {armed} (after {None if armed is None else round(armed - r['start'], 1)} s); largest deviation when settled {None if worst is None else [round(float(v), 2) for v in worst]}; lost {[x[0] for x in T if x[6]][:1]} n {sum(x[6] for x in T)} changes {T[-1][7]}")
    for n, (sig, need, after) in RULES.items():
        print(f"      {n:14s} {alarms(T, sig, need, after)}")
