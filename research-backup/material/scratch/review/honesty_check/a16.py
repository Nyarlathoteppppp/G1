import numpy as np
from realtime.simulation.world import SCENES
w=SCENES["crossing"](); print("pedestrians",len(w.walkers),[k.reactive for k in w.walkers],"pillars",sum(i.label=="pillar" for i in w.items))
for j,k in enumerate(w.walkers):
    k.advance(0.5,20.0,np.array([50.0,50.0])); p=k.position(); v=k.velocity(20.0); robot=p+0.85*v/np.linalg.norm(v); s=k.s
    for _ in range(100): k.advance(0.01,20.0,robot)
    print("walker",j,"robot stands 0.85 m ahead of it for 1 s: it walks",round(k.s-s,2),"m")
