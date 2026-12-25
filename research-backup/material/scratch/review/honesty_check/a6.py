import json, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/fo/"
for f in ("try.jsonl","try2.jsonl","multi1.jsonl","one_0.jsonl","multi2.jsonl"):
    R=[json.loads(x) for x in open(S+f)]
    print("=====",f,len(R),"keys",list(R[0].keys()) if f=="multi2.jsonl" else "")
    for t in ("new","again","moved","fresh"):
        g=sorted([r for r in R if r.get("task")==t],key=lambda r:r["seed"])
        if not g: continue
        ok=[r for r in g if r["success"]]
        print(" ==",t,len(g),"ok",len(ok),"median/max duration",np.median([r["duration_s"] for r in ok]) if ok else None,max([r["duration_s"] for r in ok]) if ok else None,"median path",np.median([r["path_m"] for r in ok]) if ok else None,"max err",max([r["error_m"] for r in ok]) if ok else None,"coll",sum(bool(r["collisions"]) for r in g),"fallen",sum(r["fallen"] for r in g))
        for r in g:
            print("   ",r["seed"],r["start"],"ok",r["success"],r["state"],"T",r["time_s"],"dur",r["duration_s"],"path",r["path_m"],"err",r["error_m"],"score",r.get("score"),"ruled",r.get("ruled_out"),"things",r.get("things"))
