import json, collections, numpy as np
from scipy.stats import fisher_exact
S="/tmp/claude-0/s/952302915169/scratchpad/md/"
C=[json.loads(x) for x in open(S+"eval_crossing.jsonl")]
F=("hold","arrival","reanchored","checked")
D=(0.2,0.7,1.2)
g=lambda u,d:[r for r in C if r["usage"]==u and r["delay"]==d]
print("contact runs per cell");
for u in F: print(u,[sum(bool(r["collisions"]) for r in g(u,d)) for d in D],"fallen",[sum(r["fallen"] for r in g(u,d)) for d in D],"success",[sum(r["success"] for r in g(u,d)) for d in D])
def share(name,sel):
    print("==",name)
    tot=[0,0,0]
    for u in F:
        v=[sum(bool([c for c in r["collisions"] if sel(c)]) for r in g(u,d)) for d in D]
        tot=[a+b for a,b in zip(tot,v)]
        print("  ",u,v)
    print("   total",tot,"of 40 each; sum",sum(tot),"of 120")
share("any contact",lambda c:True)
share("some contact with speed>0.1",lambda c:c["speed"]>0.1)
share("some contact with speed>0.05",lambda c:c["speed"]>0.05)
share("speed>0.1 and approach>0.1",lambda c:c["speed"]>0.1 and c["approach"]>0.1)
share("approach>0",lambda c:c["approach"]>0)
share("speed>0.1 and approach>0",lambda c:c["speed"]>0.1 and c["approach"]>0)
# first contact only
def first(name,sel):
    v={u:[sum(bool(r["collisions"]) and sel(r["collisions"][0]) for r in g(u,d)) for d in D] for u in F}
    print("first contact",name,v,"sum",sum(map(sum,v.values())))
first("speed>0.1",lambda c:c["speed"]>0.1)
first("speed>0.1&approach>0.1",lambda c:c["speed"]>0.1 and c["approach"]>0.1)
first("approach>0",lambda c:c["approach"]>0)
for d in D:
    pass
def fish(a,na,b,nb): return fisher_exact([[a,na-a],[b,nb-b]])[1]
n=lambda us,d:sum(bool(r["collisions"]) for u in us for r in g(u,d))
three=("hold","arrival","checked")
print("three without reanchored",[n(three,d) for d in D],"fisher .2/1.2",fish(n(three,.2),30,n(three,1.2),30),".2/.7",fish(n(three,.2),30,n(three,.7),30))
print("all four",[n(F,d) for d in D],"fisher .2/1.2",fish(n(F,.2),40,n(F,1.2),40),".2/.7",fish(n(F,.2),40,n(F,.7),40))
s=lambda us,d:sum(r["success"] for u in us for r in g(u,d))
print("success all four",[s(F,d) for d in D],"fisher",fish(s(F,.2),40,s(F,1.2),40),fish(s(F,.2),40,s(F,.7),40))
for u in F: print(u,"fisher contact .2 vs 1.2",round(fish(n((u,),.2),10,n((u,),1.2),10),3), "success", round(fish(s((u,),.2),10,s((u,),1.2),10),3))
# Cochran-Armitage like exact trend by permutation
rng=np.random.default_rng(0)
def trend(us,key):
    # paired by (usage, seed): permute delays inside each block
    X=np.array([[key(next(r for r in g(u,d) if r["seed"]==k)) for d in D] for u in us for k in range(10)],float)
    w=np.array([-1,0,1.])
    t=(X*w).sum()
    cnt=0; N=20000
    for _ in range(N):
        Y=np.take_along_axis(X,rng.permuted(np.tile(np.arange(3),(len(X),1)),axis=1),1)
        cnt+=abs((Y*w).sum())>=abs(t)-1e-9
    return t,cnt/N
print("blocked trend test contacts all four",trend(F,lambda r:bool(r["collisions"])))
print("blocked trend test contacts three",trend(three,lambda r:bool(r["collisions"])))
print("blocked trend test success all four",trend(F,lambda r:r["success"]))
print("checked 1.2 first contacts",[ (r["seed"],r["collisions"][0]["speed"],r["collisions"][0]["approach"],r["fallen"]) for r in g("checked",1.2) if r["collisions"]])
print("all contacts of checked 1.2",[ [(c["speed"],c["approach"]) for c in r["collisions"]] for r in g("checked",1.2) if r["collisions"]])
al=[c for u in F for d in D for r in g(u,d) for c in r["collisions"]]
print("number of contacts",len(al),"speed>0.1",sum(c["speed"]>0.1 for c in al),"approach>0",sum(c["approach"]>0 for c in al))
fi=[r["collisions"][0] for u in F for d in D for r in g(u,d) if r["collisions"]]
print("first contacts",len(fi),"speed>0.1",sum(c["speed"]>0.1 for c in fi),"speed>0.05",sum(c["speed"]>0.05 for c in fi),"approach>0",sum(c["approach"]>0 for c in fi),"both>0.1",sum(c["speed"]>0.1 and c["approach"]>0.1 for c in fi))
