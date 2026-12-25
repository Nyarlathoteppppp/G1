import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.simulation.robot import G1Robot
from realtime.simulation.world import World
w=World(name='flat',start=(0,0,0),goal=None); w.floor(-30,-30,30,30)
def run(cmd,T=8.0):
    r=G1Robot(w); P=[]
    while r.t<3+T:
        r.command=np.array(cmd,float) if r.t>3 else np.zeros(3)
        r.step()
        if r._n%8==0: P.append((r.t,*r.pose()))
    P=np.array(P); a=P[P[:,0]>5.0]; n=len(a); yaw=np.unwrap(a[:,3])
    dt=a[-1,0]-a[0,0]
    # mean body velocity over an integer number of steps
    d=np.diff(a[:,1:3],axis=0); c,s=np.cos(yaw[:-1]),np.sin(yaw[:-1])
    vb=np.array([(c*d[:,0]+s*d[:,1]).sum(),(-s*d[:,0]+c*d[:,1]).sum()])/dt
    return vb,(yaw[-1]-yaw[0])/dt
for cmd in [(0.05,0,0),(0.1,0,0),(0.15,0,0),(0.2,0,0),(0.3,0,0),(0.5,0,0),(0,0.1,0),(0,0.15,0),(0,0.2,0),(0,0.3,0),(0,-0.2,0),(-0.1,0,0),(-0.15,0,0),(-0.2,0,0),(0,0,0.1),(0,0,0.2),(0,0,0.3),(0,0,0.6),(0,0,-0.3),(0,0,-0.6),(0.2,0.2,0),(0.2,0,0.3)]:
    v,wz=run(cmd); print(cmd,'->',np.round(v,3),round(wz,3))
