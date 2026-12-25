"""Every "looking at G m of surface from P, R m/s": the time the search expected (G / R) against the time it took."""
import json, re, sys
import numpy as np
for f in sys.argv[1:]:
    rows = []
    for r in map(json.loads, filter(lambda l: l.startswith("{"), open(f))):
        L = r.get("log") or []
        end = r["duration_s"] or 240.0
        for k, (t, s) in enumerate(L):
            m = re.match(r"looking at ([\d.]+) m of surface from \((.*?)\), ([\d.]+) m/s", s)
            if not m: continue
            t2 = L[k + 1][0] if k + 1 < len(L) else end
            g, v = float(m.group(1)), float(m.group(3))
            exp = g / max(v, 0.005)
            rows.append((t2 - t, exp, t2 - t - exp, r["task"], r["seed"], t, m.group(2), g, v))
    a = np.array([x[:3] for x in rows])
    print(f"{f}: {len(rows)} viewing places, took {a[:, 0].sum():.0f} s, expected {a[:, 1].sum():.0f} s; excess > 10 s: {np.sum(a[:, 2] > 10)}, P50 {np.median(a[:, 2]):.1f}, P95 {np.percentile(a[:, 2], 95):.1f}, max {a[:, 2].max():.1f} s")
    for x in sorted(rows, key=lambda x: -x[2])[:8]:
        if x[2] > 8: print(f"    {x[3]:6s} {x[4]} at {x[5]:5.1f} s from ({x[6]}): took {x[0]:5.1f} s, expected {x[1]:4.1f} s, {x[7]} m at {x[8]} m/s")
