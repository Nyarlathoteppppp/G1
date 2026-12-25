import json, glob, os
S="/tmp/claude-0/s/952302915169/scratchpad/"
def load(f):
    out={}
    for x in open(f):
        x=x.strip()
        if x.startswith("{") and '"start"' in x:
            r=json.loads(x)
            if "seed" in r and "scene" in r: out.setdefault((r["scene"],r["seed"],tuple(r["start"])),[]).append(r)
    return out
E={f:load(S+"md/"+f) for f in ("eval.jsonl","eval_crossing.jsonl","eval_crossing3.jsonl","tune.jsonl")}
old=sorted(glob.glob(S+"*.txt")+glob.glob(S+"*/*.txt")+glob.glob(S+"*/*.jsonl")+glob.glob("/home/user/work/*.jsonl"))
import collections
where=collections.defaultdict(set)
stat={}
for f in old:
    if "/md/" in f or "/review/" in f: continue
    try: L=load(f)
    except Exception as e: continue
    if L: stat[f]=(len(L),sum(any(r.get("success",False) for r in v) for v in L.values()),os.path.getmtime(f))
    for k in L: where[(k[0],k[2])].add((os.path.basename(f),k[1],all(r.get("success",False) for r in L[k])))
import time
for f,(n,ok,t) in sorted(stat.items(),key=lambda x:x[1][2]): print(time.strftime("%d %H:%M",time.gmtime(t)),f.replace(S,""),n,ok)
for e,v in E.items():
    print("=====",e)
    starts=sorted({(k[1],k[0],k[2]) for k in v})
    hit=[(s,where.get((sc,st))) for s,sc,st in starts]
    print(len(starts),"starts;",sum(bool(h) for _,h in hit),"seen in earlier batches")
    for s,h in hit: print("  seed",s,sorted(h) if h else None)
