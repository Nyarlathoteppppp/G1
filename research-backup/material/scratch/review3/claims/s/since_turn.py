"""When did the persons of the six contacts of log entry 59 last turn round? Taken from the walkers themselves, not from formulas."""
import numpy as np
from realtime.simulation.world import SCENES
w=SCENES["crossing"](); W=w.walkers
print([ (k.waypoints if hasattr(k,"waypoints") else vars(k)) for k in W])
dt=0.02; T=np.arange(0,40,dt); V=[[] for _ in W]; P=[[] for _ in W]
for t in T:
    for i,k in enumerate(W):
        k.advance(dt,t,np.array([99.,99.])); V[i].append(np.array(k.velocity(t),float)); P[i].append(np.array(k.position()))
V=np.array(V); P=np.array(P)
for i in (0,2):
    v=V[i]; ch=[(round(T[n],2),"turn" if v[n-1]@v[n]<-1e-6 else "sets off" if np.linalg.norm(v[n-1])<1e-6 and np.linalg.norm(v[n])>0 else "other") for n in range(1,len(T)) if np.linalg.norm(v[n]-v[n-1])>0.3]
    print("walker",i,ch)
    for s,tc,who in ((1009,8.14,0),(1014,23.02,0),(1031,20.8,2),(1033,24.023,0),(1036,24.657,0),(1038,20.445,2)):
        if who!=i: continue
        last=[c for c in ch if c[0]<=tc][-1]; print("  contact seed",s,"at",tc,"last change",last,"since",round(tc-last[0],2))
