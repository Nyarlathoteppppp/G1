import json, numpy as np
R=json.load(open("/tmp/claude-0/s/952302915169/scratchpad/relo2/score.json"))
print(len(R),R[0])
for s in ("places","places_changed"):
    g=[r for r in R if r["set"]==s]
    ans=lambda r: None if r["answer"] is None else bool(r["answer"][0])
    print("=====",s,len(g))
    print(" plain accepted",sum(r["plain"] is not None for r in g),"right",sum(r["plain"] is True for r in g),"wrong",sum(r["plain"] is False for r in g))
    print(" checked accepted",sum(r["checked"] is not None for r in g),"right",sum(r["checked"] is True for r in g),"wrong",sum(r["checked"] is False for r in g))
    print(" walk right",sum(ans(r) is True for r in g),"wrong",sum(ans(r) is False for r in g),"unknown",sum(ans(r) is None for r in g))
    ms=[r["ms"] for r in g]; print(" ms p50",np.median(ms),"max",max(ms))
    u=[r for r in g if ans(r) is None]
    print(" unknown",len(u),"near>90 (first place)",sum(r["near"]>90 for r in u),"near_way>90 (whole walk)",sum(r["near_way"]>90 for r in u),"both",sum(r["near"]>90 and r["near_way"]>90 for r in u))
    print(" unknown: distribution of near_way when finite",np.percentile([r["near_way"] for r in u if r["near_way"]<=90],[0,25,50,75,100]).round(2) if any(r["near_way"]<=90 for r in u) else None)
    print(" unknown: number of places walked",{k:sum(r["way"]==k for r in u) for k in range(1,6)})
    a=[r for r in g if r["near"]>90]; b=[r for r in g if r["near_way"]>90]
    print(" all: first place sees none",len(a),"whole walk none",len(b),"plain wrong among first-none",sum(r["plain"] is False for r in a),"joined among whole-none",sum(ans(r) is not None for r in b))
b=[r for r in R if r["near_way"]>90]
print("both sets: whole walk none",len(b),"joined",sum(r["answer"] is not None for r in b))
