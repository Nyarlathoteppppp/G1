import json, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/"
M=[json.loads(x) for x in open(S+"fo/multi2.jsonl")]
for t in ("new","again","moved","fresh"):
    g=[r for r in M if r["task"]==t]; ok=[r for r in g if r["success"]]
    print(t,len(ok),"/",len(g),"duration median/max",np.median([r["duration_s"] for r in ok]),max(r["duration_s"] for r in ok),"| time_s median/max",np.median([r["time_s"] for r in ok]),max(r["time_s"] for r in ok),"| map error cm max",max(r["map_error_cm"] or 0 for r in g),"error max",max(r["error_m"] for r in ok))
a={r["seed"]:r for r in M if r["task"]=="again"}; f={r["seed"]:r for r in M if r["task"]=="fresh"}
print("fresh on the seeds of again: duration",np.median([f[s]["duration_s"] for s in a]),"again",np.median([r["duration_s"] for r in a.values()]))
print("paired gain",np.round([f[s]["duration_s"]-a[s]["duration_s"] for s in sorted(a)],1))
