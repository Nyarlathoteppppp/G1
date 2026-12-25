import json, collections, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/md/"
for f in ("tune.jsonl","eval.jsonl","eval_crossing.jsonl","eval_crossing3.jsonl"):
    rows=[json.loads(x) for x in open(S+f)]
    print("=====",f,len(rows), "scene",{r["scene"] for r in rows},"model",{r["model"] for r in rows})
    kinds=collections.OrderedDict()
    for r in rows: kinds.setdefault((r["usage"],r["delay"],r["lookahead"]),[]).append(r)
    for k in sorted(kinds,key=lambda k:(k[1],k[0],k[2] or 0)):
        g=kinds[k]
        ok=[r for r in g if r["success"]]
        cont=[r for r in g if r["collisions"]]
        fallen=[r for r in g if r["fallen"]]
        modes=collections.Counter(r["mode"] for r in g)
        tm=np.median([r["time_s"] for r in ok]) if ok else None
        pen=np.median([r["time_s"] if r["success"] else 120.0 for r in g])
        near=[r for r in g if r["goal_distance_m"]<0.6]
        print(k,"n",len(g),"ok",len(ok),"contact",len(cont),"fallen",len(fallen),"modes",dict(modes),"t50ok",tm,"t50pen",round(pen,1),"reached",len(near), "seeds",sorted(r["seed"] for r in g))
