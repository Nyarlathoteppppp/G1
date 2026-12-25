import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime import _core
from realtime.tests.test_safety_and_planner import Room
for person,kw in (((2.0,0.0,-1.0),{}),((2.0,0.0,-1.0),dict(w_goal=0.0,max_vx=0.1,min_vx=0.0)),((2.6,0.0,-1.2),{}),((2.6,0.2,-1.2),{})):
  for creep in (0,-0.08):
    c=_core.LocalPlannerConfig()
    for k,v in kw.items(): setattr(c,k,v)
    c.creep=np.array([0,creep,0.])
    m=_core.MovingDisc(np.array(person[:2]),np.array([person[2],0.]),0.22,0.1)
    r=Room(8.0).plan((0,0,0),(2.5,0.),(0,0,0),moving=[m],config=c)
    p=np.asarray(r.trajectory); t=0.12*np.arange(1,len(p)+1)
    gap=np.hypot(p[:,0]-(person[0]+person[2]*t),p[:,1]-person[1])-0.22
    print(person,kw,creep,'->',r.feasible,np.round(r.command,2),'end',np.round(p[-1],2),'gap of the centre',round(gap.min(),2))
