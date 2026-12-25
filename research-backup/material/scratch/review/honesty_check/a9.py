import json, re, collections
S="/tmp/claude-0/s/952302915169/scratchpad/fo/"
R=[json.loads(x) for x in open(S+"multi2.jsonl")]
print(len(R), collections.Counter(r.get("task", r.get("kind")) for r in R)); print(sorted(R[0].keys()))
no=[]; yes=[]
for r in R:
    log=r.get("search",{}).get("log",[]) if isinstance(r.get("search"),dict) else r.get("log",[])
    for e in log:
        s=str(e)
        if "best score" in s or "not confirmed" in s: no.append(s)
        if "found" in s and "score" in s: yes.append(s)
print("refused from close by",len(no)); [print("  ",x[:160]) for x in no[:20]]
print("found",len(yes)); [print("  ",x[:160]) for x in yes[:6]]
print(collections.Counter(re.findall(r"best score ([0-9.]+)"," ".join(no))))
