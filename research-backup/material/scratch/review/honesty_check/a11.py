import json, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/"
C=[json.loads(x) for x in open(S+"md/eval_crossing.jsonl")]
F=[r for r in C if r["usage"] in ("hold","arrival","reanchored","checked")]
print("cells: share of runs with any contact / first contact while the robot moves faster than 0.1 m/s / any contact with speed and approach > 0.1")
for u in ("hold","arrival","reanchored","checked"):
    for d in (.2,.7,1.2):
        g=[r for r in F if r["usage"]==u and r["delay"]==d]
        print("  ",u,d,sum(bool(r["collisions"]) for r in g),sum(bool(r["collisions"]) and r["collisions"][0]["speed"]>0.1 for r in g),sum(any(c["speed"]>0.1 and c["approach"]>0.1 for c in r["collisions"]) for r in g),
              "fallen",sum(r["fallen"] for r in g))
print([ (r["seed"],r["delay"],r["collisions"][:2]) for r in F if r["collisions"] and r["collisions"][0].get("what",r["collisions"][0].get("with",""))=="pillar"])
print(F[0]["collisions"][:1], F[0].keys())
M=[json.loads(x) for x in open(S+"fo/multi2.jsonl")]
a={r["seed"]:r for r in M if r["task"]=="again"}; f={r["seed"]:r for r in M if r["task"]=="fresh"}
print("fresh all",np.median([r["time_s"] for r in f.values()]),"fresh on the seeds of again",np.median([f[s]["time_s"] for s in a]),"again",np.median([r["time_s"] for r in a.values()]))
m={r["seed"]:r for r in M if r["task"]=="moved"}
print("moved",{s:(r["success"],r["time_s"]) for s,r in m.items()},"median of successes",np.median([r["time_s"] for r in m.values() if r["success"]]),"with failures as 240",np.median([r["time_s"] if r["success"] else 240. for r in m.values()]))
print("path medians",{t:np.median([r["path_m"] for r in M if r["task"]==t and r["success"]]).round(1) for t in ("new","again","moved","fresh")})
print("positions of refused candidates / first candidate in every run", [ [str(e)[:90] for e in r["log"]][:2] for r in M if r["task"]=="new"][:3])
