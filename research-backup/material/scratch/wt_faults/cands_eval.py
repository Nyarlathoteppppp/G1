import json, sys, numpy as np
rows = json.load(open(sys.argv[1]))
MARGIN, INL = 0.06, 0.60
def decide(cand, doubt, near=None):
    """Rule of `relocalize`; candidates are in the order of the match."""
    c = sorted(cand, key=lambda x: -x[0])
    kept, others = [], []
    for x in c:
        s, ok = x[0], x[0] >= INL
        if not ok:
            others.append(x); continue
        conflict = x[7] + x[8]
        if conflict <= x[9]: kept.append(x)
        elif conflict < doubt * x[9]: others.append(x)
    if not kept: return None
    b = kept[0]
    second = 0.0
    for x in sorted(kept[1:] + others, key=lambda x: -x[0]):
        d = np.linalg.norm(np.subtract(x[1:4], b[1:4])); a = abs((x[4] - b[4] + np.pi) % (2 * np.pi) - np.pi)
        if d > 0.5 or a > 0.15:
            second = x[0]; break
    return b[5] if b[0] - second >= MARGIN else None
for name in ("places", "places_changed"):
    rs = [r for r in rows if r["set"] == name]
    print(name, len(rs), "searches;", "recorded ok:", sum(r["ok"] for r in rs))
    R = [min((x[7] + x[8]) for x in r["cand"] if x[5] and x[0] >= INL) for r in rs if any(x[5] and x[0] >= INL for x in r["cand"])]
    W = [min((x[7] + x[8]) for x in r["cand"] if not x[5] and x[0] >= INL) for r in rs if any(not x[5] and x[0] >= INL for x in r["cand"])]
    print("   contradiction at the right place [m]: n", len(R), "p50 p80 p90 p95 max", np.percentile(R, [50, 80, 90, 95, 100]).round(2))
    print("   smallest at a wrong place [m]:       n", len(W), "min p5 p10 p20 p50", np.percentile(W, [0, 5, 10, 20, 50]).round(2))
    for doubt in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 6.0):
        a = [decide(r["cand"], doubt) for r in rs]
        print(f"   doubt {doubt}: right {sum(x is True for x in a)} wrong {sum(x is False for x in a)} unknown {sum(x is None for x in a)}")
