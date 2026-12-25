"""The real ModelFollower and OraclePredictor code on a straight route, kinematic robot, schedule of the benchmark. No walls, no noise."""
import numpy as np, sys
from types import SimpleNamespace as NS
from realtime.benchmarks.model_delay import ModelFollower
from realtime.vision.lingbot_local import OraclePredictor, OracleConfig
from realtime.navigation.reanchor import StampedPath
from realtime.navigation.navigator import Mode
from realtime.runtime.messages import Goal
from realtime.config import g1
from realtime.geometry import make, rot, inv, transform
import inspect
route=np.column_stack([np.arange(0,4000,0.5),np.zeros(8000)])
near=lambda x: route[max(0,int((x-3)/0.5)):int((x+8)/0.5)]
def run(usage,L,delay,T=90.0,y0=0.02,lag=(0.35,0.15),noise=0.0,seed=0,exact=True,tick=0.2,plan=0.1,cmd_delay=0.06,compensate=True):
    f=ModelFollower(g1.core_config().navigator,usage,L)
    f.goal=Goal(1,np.array([3900.0,0.0]),None,""); f.mode=Mode.GOTO; f.guidance=NS(T_map_odom=np.eye(4),t=0.0)
    p=OraclePredictor(OracleConfig(noise=noise)); rng=np.random.default_rng(seed)
    x,y,th,v,w=10.0,y0,0.0,0.0,0.0; cmd=np.zeros(3); dt=0.01
    pred=None; job=None; q=[]; nt=0.0; npl=0.05; Y=[]
    pose=lambda a,b,c: make(rot("z",c),[a,b,0.0])
    for i in range(int(T/dt)):
        t=i*dt
        if job is not None and t>=job[0]-1e-9: pred=job[1]; job=None
        if t>=nt-1e-9:
            nt+=tick
            if job is None:
                P=pose(x,y,th); d=delay if exact else max(0.2*delay,rng.normal(delay,0.05*delay))
                job=(t+d,StampedPath(t,p.predict(near(x),P,rng),P,"oracle",1))
        if t>=npl-1e-9:
            npl+=plan
            h=cmd_delay if compensate else 0.0
            P=pose(x+v*np.cos(th)*h,y+v*np.sin(th)*h,th+w*h)
            o=f.step(t,None,P,np.array([v,0,w]),0.1,pred)
            q.append((t+cmd_delay,o.command.copy()))
        while q and q[0][0]<=t+1e-9: cmd=q.pop(0)[1]
        v+=(cmd[0]-v)*(1-np.exp(-dt/lag[0])) if lag[0] else cmd[0]-v
        w+=(cmd[2]-w)*(1-np.exp(-dt/lag[1])) if lag[1] else cmd[2]-w
        x+=v*np.cos(th)*dt; y+=v*np.sin(th)*dt; th+=w*dt
        Y.append((y,th,v,w))
    Y=np.array(Y); n=len(Y)
    a=np.abs(Y[int(.75*n):,0]).max()
    return a,Y[int(.5*n):,2].mean(),x-10
if __name__=="__main__":
    for lag in ((0.35,0.15),(0,0)):
        for usage in ("hold","arrival","reanchored"):
            for L in (0.6,1.0,1.5):
                r=[]
                for d in (0.2,0.3,0.4,0.5,0.6,0.7,0.8,0.9,1.0,1.1,1.2,1.4,1.6):
                    a,vm,_=run(usage,L,d,lag=lag); r.append(f"{d}:{a:.3f}")
                print("lag",lag,usage,"L",L,"offset in the last quarter [m] after a start at 0.02 m |"," ".join(r),flush=True)
