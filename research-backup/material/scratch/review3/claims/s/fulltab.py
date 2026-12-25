import json, sys, numpy as np
D="/tmp/claude-0/s/952302915169/scratchpad/ped/full/"
R={}
for n in ("blind","c0","ghost1","turn2","turn8"):
    R[n]={r["seed"]:r for r in (json.loads(l) for l in open(D+n+"_crossing_1000.txt") if l.startswith("{")) if "seed" in r}
for n,r in R.items():
    print("==",n,len(r))
    for s in sorted(r):
        y=r[s]
        if y["collisions"] or y["fallen"] or not y["success"]:
            print("  ",s,"start",y["start"],"mode",y["mode"],"fallen",y["fallen"],"time",y["time_s"],"before release",y.get("contacts_before_release"),[(c.get("what"),round(c["t"],2),round(c.get("approach",9),2)) for c in y["collisions"]])
S=sorted(R["turn8"])
print("starts equal to turn8:",{n:sum(R[n][s]["start"]==R["turn8"][s]["start"] for s in S if s in R[n]) for n in R})
print("starts that differ blind/turn8",[(s,R["blind"][s]["start"],R["turn8"][s]["start"]) for s in S if R["blind"][s]["start"]!=R["turn8"][s]["start"]])
for n,r in R.items():
    t=np.array([r[s]["time_s"] for s in S]); g=np.array([r[s]["min_pedestrian_gap_m"] for s in S],float); st=np.array([r[s].get("standing_s",np.nan) for s in S])
    print(n,"mean time %.2f median %.1f p95 %.1f max %.1f | ped gap min %.3f p5 %.2f p50 %.2f | stood mean %.2f max %.1f | path p50 %.1f mean %.2f"%(t.mean(),np.median(t),np.percentile(t,95),t.max(),np.nanmin(g),np.nanpercentile(g,5),np.nanmedian(g),np.nanmean(st),np.nanmax(st),np.median([r[s]["path_m"] for s in S]),np.mean([r[s]["path_m"] for s in S])))
for a,b in (("blind","c0"),("c0","ghost1"),("ghost1","turn2"),("c0","turn2"),("ghost1","turn8"),("c0","turn8"),("turn2","turn8"),("blind","turn8")):
    com=[s for s in S if R[a][s]["start"]==R[b][s]["start"]]
    d=np.array([R[b][s]["time_s"]-R[a][s]["time_s"] for s in com]); bs=np.random.default_rng(0).choice(d,(4000,len(d))).mean(1)
    print(f"{b} minus {a}: {d.mean():+.2f} s [{np.percentile(bs,2.5):+.2f},{np.percentile(bs,97.5):+.2f}] median {np.median(d):+.2f} n {len(d)}")
