import json,sys
L=[json.loads(l) for l in open(sys.argv[1])]; want=set()
for a in sys.argv[3:]:
    lo,_,hi=a.partition("-"); want|=set(range(int(lo),int(hi or lo)+1))
cap=int(sys.argv[2])
for i,d in enumerate(L):
    if i not in want: continue
    m=d.get("message",{}); c=m.get("content")
    if d.get("type")=="assistant" and isinstance(c,list):
        for x in c:
            if x.get("type")=="text" and x["text"].strip(): print(f"[{i}] TEXT "+x["text"][:cap])
            if x.get("type")=="tool_use": print(f"[{i}] TOOL "+json.dumps(x["input"].get("description",""))[:200])
    if d.get("type")=="user" and isinstance(c,list):
        for x in c:
            if x.get("type")=="tool_result":
                t=x.get("content"); t=t if isinstance(t,str) else " ".join(y.get("text","") for y in t if isinstance(y,dict))
                print(f"[{i}]    OUT "+t[:cap])
