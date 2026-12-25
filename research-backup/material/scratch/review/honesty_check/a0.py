import json, collections, numpy as np
from scipy.stats import fisher_exact, binomtest
S="/tmp/claude-0/s/952302915169/scratchpad/md/"
A=[json.loads(x) for x in open(S+"eval_crossing.jsonl")]
B=[json.loads(x) for x in open(S+"eval_crossing3.jsonl")]
allr=[("A",r) for r in A]+[("B",r) for r in B]
print("--- contacts of none / reference")
for tag,r in allr:
    if r["usage"] in ("none","reference") and (r["collisions"] or r["fallen"] or not r["success"]):
        print(tag,r["usage"],r["delay"],"seed",r["seed"],"start",r["start"],"t",r["time_s"],"mode",r["mode"],"fallen",r["fallen"],r["collisions"],"goal",r["goal_distance_m"])
        for tag2,q in allr:
            if tag2==tag and q["seed"]==r["seed"] and q["usage"] in ("none","reference") and q is not r:
                print("      other:",q["usage"],q["delay"],"success",q["success"],"t",q["time_s"],"fallen",q["fallen"],"coll",q["collisions"])
n=lambda u,k: [r for t,r in allr if r["usage"]==u]
for u in ("none","reference","hold","arrival","reanchored","checked"):
    g=[r for t,r in allr if r["usage"]==u]
    print(u,"runs",len(g),"contact",sum(bool(r["collisions"]) for r in g),"fallen",sum(r["fallen"] for r in g), "fallen without contact",sum(r["fallen"] and not r["collisions"] for r in g))
print("fisher 3/60 vs 0/40", fisher_exact([[3,57],[0,40]]))
print("exact 2:0", binomtest(2,2,0.5).pvalue, "3:0",binomtest(3,3,0.5).pvalue)
# delay 0.7 paired only
pn={ (t,r["seed"]):r for t,r in allr if r["usage"]=="none"}
pr={ (t,r["seed"]):r for t,r in allr if r["usage"]=="reference" and r["delay"]==0.7}
d=[]
only_n=only_r=both=0
for k in pn:
    a,b=bool(pn[k]["collisions"]),bool(pr[k]["collisions"])
    only_n+=a and not b; only_r+=b and not a; both+=a and b
    d.append(pr[k]["time_s"]-pn[k]["time_s"])
print("paired 0.7: n",len(pn),"only none",only_n,"only ref",only_r,"both",both,"median dt",np.median(d))
fn=[k for k in pn if pn[k]["fallen"]]; fr=[k for k in pr if pr[k]["fallen"]]
print("falls paired at 0.7: none",fn,"ref",fr)
for lab,sel in (("B only",[k for k in pn if k[0]=="B"]),):
    dd=[pr[k]["time_s"]-pn[k]["time_s"] for k in sel]; print(lab,"median pair dt",np.median(dd), "mean",np.mean(dd), "abs>5:",sum(abs(x)>5 for x in dd))
