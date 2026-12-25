import json,glob,numpy as np
P="/tmp/claude-0/s/952302915169/scratchpad/ped/"
def load(v,n,s):
    try: return {r["seed"]:r for r in map(json.loads,open(f"{P}{v}/{n}_{s}.jsonl"))}
    except FileNotFoundError: return {}
for v,pairs in (("v8",(("p05c3","p05c6"),("p00c3","p05c3"),("p05c3","p10c3"))),("v7",(("t05c3","t05c6"),("none","t05c3")))):
    for s in ("conflict","returns","crossing","passage","crowd"):
        for a,b in pairs:
            A,B=load(v,a,s),load(v,b,s); K=sorted(set(A)&set(B))
            if not K: continue
            d=np.array([B[k]["time_s"]-A[k]["time_s"] for k in K]); bs=np.random.default_rng(0).choice(d,(4000,len(d))).mean(1)
            c=lambda X:sum(any(x["allowed"] for x in X[k]["contacts"]) for k in K); m=lambda X:sum(X[k]["mode"]!="arrived" for k in K)
            low=lambda X:[g for k in K for g in X[k].get("meetings",[]) if np.isfinite(g)]
            print(f"{v} {s:9s} {b} minus {a}: {d.mean():+5.2f} s [{np.percentile(bs,2.5):+.2f},{np.percentile(bs,97.5):+.2f}] median {np.median(d):+.1f} n {len(K)} | contact runs {c(A)} -> {c(B)} | not arrived in 90 s {m(A)} -> {m(B)}" + (f" | contacts/meetings {sum(g<0 for g in low(A))}/{len(low(A))} -> {sum(g<0 for g in low(B))}/{len(low(B))}" if low(A) else ""))
