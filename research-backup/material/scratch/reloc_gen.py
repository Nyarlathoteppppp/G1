# Synthesises 2 s of standing-robot scans at many places of the office: covered by the stored map or not.
import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.simulation.world import SCENES
from realtime.simulation.sensors import Mid360
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.geometry import make, rot
from realtime import _core
from realtime.config import g1
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'
import inspect
w=SCENES['office'](); sc,_=w.scene()
rng=np.random.default_rng(5)
poses=start_poses('office',int(sys.argv[1]),seed=77,clearance=0.45)
class Still:
    def __init__(self,T): self.T=T
    def at(self,t):
        n=len(t); return np.repeat(self.T[None,:3,:3],n,0), np.repeat(self.T[None,:3,3],n,0)
clouds,Ts=[],[]
for i,(x,y,yaw) in enumerate(poses):
    tilt=rng.normal(0,0.03,2)
    T=make(rot('z',yaw)@rot('y',tilt[0])@rot('x',tilt[1]),[x,y,0.79])@g1.T_BODY_IMU
    lid=Mid360(np.random.default_rng(1000+i)); parts=[]
    for k in range(20):
        s=lid.scan(sc,Still(T),0.1*(k+1)); X=g1.T_IMU_LIDAR
        parts.append(s.xyz@X[:3,:3].T.astype(np.float32)+X[:3,3].astype(np.float32))
    c=_core.voxel_filter(np.concatenate(parts).astype(np.float32),0.12); clouds.append(c); Ts.append(T)
np.savez_compressed(O+'queries.npz',T=np.array(Ts),n=[len(c) for c in clouds],cloud=np.concatenate(clouds))
print(len(clouds),np.mean([len(c) for c in clouds]))
