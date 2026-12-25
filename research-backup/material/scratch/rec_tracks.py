# Records what the local map is fed with in the crossing scene, plus the true pedestrians in the odometry frame.
import sys; S=sys.argv[7] if len(sys.argv)>7 else '/home/user/G1'; sys.path.insert(0,S)
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.geometry import transform, inv, yaw_of
seed,x,y,yaw,T1,out=int(sys.argv[1]),*map(float,sys.argv[2:6]),sys.argv[6]
w=SCENES['crossing'](); w.start=(x,y,yaw)
sim=ClosedLoop(w,RunConfig(seed,T1,progress=False))
front=sim.core.front; L=front.local
rec=[]
class Spy:
    def __getattr__(self,k): return getattr(L,k)
    def update(self,t,xyz,origin,foot,*a):
        M=sim.T_true_map
        if M is not None:
            Mi=inv(M); now=sim.robot.t
            wk=[]
            for q in sim.world.walkers:
                p=transform(Mi,np.array([[*q.position(),0.0]]))[0,:2]; v=Mi[:2,:2]@q.velocity(now)
                wk.append([*p,*v])
            rec.append((t,now,np.asarray(xyz,np.float32).copy(),np.asarray(origin,float).copy(),np.asarray(foot,float).copy(),np.array(wk)))
        return L.update(t,xyz,origin,foot,*a)
front.local=Spy()
sim.run()
np.savez(out,t=[r[0] for r in rec],now=[r[1] for r in rec],n=[len(r[2]) for r in rec],xyz=np.concatenate([r[2] for r in rec]),origin=[r[3] for r in rec],foot=[r[4] for r in rec],walk=[r[5] for r in rec])
print(out,len(rec))
