import json, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/"
M=[json.loads(x) for x in open(S+"fo/multi2.jsonl")]
print("wall",{(r["task"],r["seed"]):r["wall_s"] for r in M})
r=[r for r in M if r["task"]=="new" and r["seed"]==9][0]
print({k:v for k,v in r.items() if k!="log"})
for e in r["log"]: print("  ",e)
