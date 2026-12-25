import json, numpy as np
R=json.load(open("/tmp/claude-0/s/952302915169/scratchpad/relo2/score.json"))
for s in ("places","places_changed"):
    u=[r for r in R if r["set"]==s and r["answer"] is None]
    v=np.array([r["near_way"] for r in u]); n=np.array([r["near"] for r in u])
    print(s,"unknown",len(u))
    for a,b in ((0,1),(1,2),(2,4),(4,6),(6,90),(90,100)):
        print(f"   nearest keyframe in sight on the whole walk {a}-{b}: {((v>=a)&(v<b)).sum()}   (at the first place: {((n>=a)&(n<b)).sum()})")
    g=[r for r in R if r["set"]==s]
    for a,b in ((0,1),(1,2),(2,4),(4,6),(6,90),(90,100)):
        k=[r for r in g if a<=r["near_way"]<b]
        print(f"      walks with near_way {a}-{b}: {len(k)}, recognised {sum(r['answer'] is not None for r in k)}")
