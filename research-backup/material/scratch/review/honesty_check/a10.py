import json, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/md/"
O=[json.loads(x) for x in open(S+"eval.jsonl")]; C=[json.loads(x) for x in open(S+"eval_crossing.jsonl")]
for name,R in (("office",O),("crossing",C)):
    base={r["seed"]:r for r in R if r["usage"]=="none"}
    print("==",name,"none times",{s:base[s]["time_s"] for s in sorted(base)})
    for u in ("hold","arrival","reanchored","checked","reference"):
        for d in (0.2,0.7,1.2):
            g=[r for r in R if r["usage"]==u and r["delay"]==d]; ok=[r for r in g if r["success"]]
            if not ok: print("  ",u,d,"no success; time-outs",sum(r["time_s"]>=119.9 for r in g)); continue
            print("  ",u,d,"n ok",len(ok),"median ok",round(float(np.median([r["time_s"] for r in ok])),1),"none on the same starts",round(float(np.median([base[r["seed"]]["time_s"] for r in ok])),1),
                  "time-outs",sum(r["time_s"]>=119.9 for r in g),"median with failures=120",round(float(np.median([r["time_s"] if r["success"] else 120. for r in g])),1),
                  "median paired difference on ok",round(float(np.median([r["time_s"]-base[r["seed"]]["time_s"] for r in ok])),1),"reached goal",sum(r["mode"]=="arrived" for r in g))
age={}
for d in (0.2,0.7,1.2):
    a=[r["prediction_age_s_p50_max"] for r in O+C if r["delay"]==d and r["prediction_age_s_p50_max"]]
    print("age",d,"median of medians",np.median([x[0] for x in a]),"largest",max(x[1] for x in a),"median of largest",np.median([x[1] for x in a]))
for d in (0.2,0.7,1.2):
    a=[r["usable"] for r in O if r["usage"]=="reference" and r["delay"]==d]; b=[r["usable"] for r in O if r["usage"]=="checked" and r["delay"]==d]
    print("usable share office",d,"reference",round(np.mean(a),3),"checked",round(np.mean(b),3))
print("off route", {(u,d):round(float(np.mean([r["off_route_mean_m"] for r in O if r["usage"]==u and r["delay"]==d])),3) for u in ("none","hold","arrival","reanchored","reference") for d in ((0.0,) if u=="none" else (0.2,0.7,1.2))})
print("turn rms", {(u,d):round(float(np.mean([r["turn_rms"] for r in O if r["usage"]==u and r["delay"]==d])),3) for u in ("none","hold","arrival","reanchored","reference") for d in ((0.0,) if u=="none" else (0.2,0.7,1.2))})
