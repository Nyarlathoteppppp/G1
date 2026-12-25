import json, sys
def rows(f): return {(r["task"], r["seed"]): r for r in map(json.loads, filter(lambda l: l.startswith("{"), open(f)))}
a, b = rows("/tmp/claude-0/s/952302915169/scratchpad/fo/multi2.jsonl"), rows("/tmp/claude-0/s/952302915169/scratchpad/wt_find/final.jsonl")
for k in sys.argv[1:]:
    t, s = k.split(":"); 
    for n, d in (("before", a), ("after", b)):
        r = d[(t, int(s))]; print(f"== {k} {n}: {r['success']} {r['duration_s']} s {r['path_m']} m {r['min_clearance_m']}")
        for x in r["log"]: print("    ", x[0], x[1][:110])
