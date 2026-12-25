# The same places, but two people stand near the robot, and one door that was open is closed now.
import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.simulation.world import SCENES
from realtime.simulation.sensors import Mid360
from realtime import _core
from realtime.config import g1
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'
q=np.load(O+'queries.npz'); rng=np.random.default_rng(9)
doors=[(1.2,1.0,2.15,1.0),(9.4,1.0,10.35,1.0),(3.4,-1.1,4.35,-1.1),(7.0,-1.1,7.95,-1.1)]
class Still:
    def __init__(self,T): self.T=T
    def at(self,t): n=len(t); return np.repeat(self.T[None,:3,:3],n,0), np.repeat(self.T[None,:3,3],n,0)
clouds,meta=[],[]
for i,T in enumerate(q['T']):
    w=SCENES['office'](); p=T[:2,3]; n=0
    for _ in range(200):
        if n==2: break
        a,r=rng.uniform(-np.pi,np.pi),rng.uniform(0.8,3.0); x=p+r*np.array([np.cos(a),np.sin(a)])
        if w.clearance(np.array([*x,0.0]))>0.3: w.cylinder(x[0],x[1],0,0.22,1.7,label='someone'); n+=1
    k=rng.integers(4); w.wall(*doors[k])
    sc,_=w.scene(); lid=Mid360(np.random.default_rng(5000+i)); X=g1.T_IMU_LIDAR; parts=[]
    for j in range(20): parts.append(lid.scan(sc,Still(T),0.1*(j+1)).xyz@X[:3,:3].T.astype(np.float32)+X[:3,3].astype(np.float32))
    clouds.append(_core.voxel_filter(np.concatenate(parts).astype(np.float32),0.12)); meta.append((n,k))
np.savez_compressed(O+'queries_changed.npz',T=q['T'],n=[len(c) for c in clouds],cloud=np.concatenate(clouds),meta=meta)
print(len(clouds),np.mean([m[0] for m in meta]))
