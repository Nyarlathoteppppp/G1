"""How the robot and the person came together in the planar bench. why.py SCENE SEED..."""
import sys
import numpy as np
from realtime.benchmarks import encounters as E
for s in map(int, sys.argv[2:]):
    tr=[]; r=E.run(sys.argv[1], s, trace=tr)
    for c in [c for c in r["contacts"] if c["allowed"]]:
        i=c["who"]; print(f"--- {sys.argv[1]} {s}: contact {c['t']} with {i}, approach {c['approach']}, mode {r['mode']} {r['time_s']}")
        prev=None
        for k in [k for k in tr if c["t"]-4.6<=k["t"]<=c["t"]+0.05][::3]:
            q,o=k["q"],k["out"]; p,v=k["people"][i]; n=max(1e-6,np.linalg.norm(v)); u=v/n
            rel=q[:2]-p; along=rel@u; off=rel@np.array([-u[1],u[0]])
            tk=min(k["tracks"],key=lambda t:np.linalg.norm(t.position-p),default=None)
            seen="-" if tk is None or np.linalg.norm(tk.position-p)>0.9 else f"({tk.velocity[0]:5.2f},{tk.velocity[1]:5.2f}) hits {tk.hits}"
            others=sum(np.linalg.norm(p2-q[:2])<3 for j,(p2,_) in enumerate(k["people"]) if j!=i)
            hd=np.degrees((np.arctan2(u[1],u[0])-q[2]+np.pi)%(2*np.pi)-np.pi)
            print(f"{k['t']-c['t']:5.1f}  person v {n:4.2f}, robot is {along:5.2f} ahead of it and {off:5.2f} beside its line; person walks at {hd:4.0f} deg to the robot; track {seen}; cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} v {k['v'][0]:5.2f} {k['v'][1]:5.2f} limit {o.speed_limit:.2f} {o.mode.value} others<3m {others}")
