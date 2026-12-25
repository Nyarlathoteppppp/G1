import json, sys, math
which, lo, hi, every = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
rows = [json.loads(l) for l in open("traces.jsonl")]
r = [r for r in rows if "(0, 0, 0)" in r["name"]][which]
print(r["name"], which)
n = lambda v: (math.sqrt(sum(a*a for a in v[:3])), math.sqrt(sum(a*a for a in v[3:6])), v[6])
for x in [x for x in r["trace"] if lo <= x[0] <= hi][::every]:
    print("  %6.1f L%s %-10s dev %.2f deg %.1f cm %5.1f ms | err %.2f %.1f %5.1f | sig %.2f %.1f %.1f %s chg %s %s susp %s" % (x[0], x[1], x[2], *n(x[3]), *n(x[5]), *n(x[4]), "LOST" if x[6] else "", x[7], "settled" if x[8] else "", x[10]))
