import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.simulation.robot import G1Robot
from realtime.simulation.world import SCENES
w=SCENES['office'](); r=G1Robot(w); P=[]
while r.t<40:
    t=r.t
    r.command=np.array([0.5,0,0.]) if 5<t<9 else np.zeros(3)
    r.step()
    if r._n%400==0: P.append((r.t,*r.pose()))
P=np.array(P); i=P[:,0]>10
print('drift standing first 5s',np.ptp(P[P[:,0]<5][:,1:3],0),'after walk', np.ptp(P[i][:,1:3],0), 'yaw',np.ptp(P[i][:,3]), 'x at end',P[-1])
