import json, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/"
R=json.load(open(S+"relo2/score.json"))
for st in ("places","places_changed"):
    g=[r for r in R if r["set"]==st]; o=[r for r in g if r["near"]>90]
    print(st,len(g),"no mapped keyframe in sight at the query",len(o),"plain accepted: wrong",sum(r["plain"] is False for r in o),"right",sum(r["plain"] is True for r in o),"| all wrong plain",sum(r["plain"] is False for r in g),
          "| checked wrong",sum(r["checked"] is False for r in g),"near of the wrong ones",[round(r["near"],1) for r in g if r["checked"] is False])
    n=[r for r in g if r["near"]<1.0]; print("   places with a keyframe within 1 m",len(n),"checked right",sum(r["checked"] is True for r in n),"plain right",sum(r["plain"] is True for r in n),"plain wrong",sum(r["plain"] is False for r in n))
    k=[r for r in g if r["near_way"]<90]; print("   walks that do see the mapped part",len(k),"unknown",sum(r["answer"] is None for r in k),"= %.1f%%"%(100*np.mean([r["answer"] is None for r in k])),"within 4 m",sum(r["near_way"]<4 for r in k),"of these unknown",sum(r["near_way"]<4 and r["answer"] is None for r in k))
ms=[r["ms"] for r in R]; print("search ms median",np.median(ms).round(0),"max",max(ms))
