"""Stability of pure pursuit on a straight line with dead time: ideal bound and the schedule of model_delay.py."""
import numpy as np
from math import atan
from scipy.optimize import brentq
# characteristic equation  l^2 + 2 (l + 1) exp(-l T) = 0, T = tau v / L
w=np.sqrt(2+2*np.sqrt(2)); print("critical w",w,"T_c",atan(w)/w, "-> tau_c L=0.6",atan(w)/w*0.6/0.5,"L=1.0",atan(w)/w*1.0/0.5)

def growth(usage,L,delay,v=0.5,lag=0.0,tick=0.2,plan=0.1,T=400.0,dt=0.005,exec_delay=0.0,phase=0.0,predict=True):
    """Linear loop: y' = v th, th' = w, w follows the command with a first-order lag. Returns the growth rate of the envelope [1/s]."""
    n=int(T/dt); y,th,w=1e-3,0.0,0.0; cmd=0.0
    busy=None; ans=None; nxt_tick=0.0; nxt_plan=phase; hist=[]
    Y=np.empty(n); TH=np.empty(n)
    pend=[]
    scale=0.0
    logs=[]
    for i in range(n):
        t=i*dt
        Y[i]=y; TH[i]=th
        if busy is not None and t>=busy[0]-1e-9:
            # answer: observed offset and heading, and the state at the arrival
            ans=dict(yo=busy[1],tho=busy[2],new=True); busy=None
        if t>=nxt_tick-1e-9:
            nxt_tick+=tick
            if busy is None: busy=(t+delay,y,th)
        if t>=nxt_plan-1e-9:
            nxt_plan+=plan
            if ans is not None:
                if ans["new"]:
                    ans["ya"],ans["tha"],ans["new"]=y,th,False
                    held=-(2*v/L)*(ans["yo"]/L+ans["tho"])
                if usage=="hold": c=held
                elif usage=="arrival":      # the path starts at the arrival pose: line at offset -yo in a frame turned by -tho
                    # position of the robot relative to the line as the robot believes it
                    ye=ans["yo"]+(y-ans["ya"])+0*0; the=ans["tho"]+(th-ans["tha"])
                    # moving along x by v*(t-ta) in the wrongly turned frame: the believed line has the slope (tha-tho) in the world
                    adv=v*(t-ans.setdefault("ta",t)); ye=ans["yo"]+(y-ans["ya"])-(ans["tha"]-ans["tho"])*adv
                    c=-(2*v/L)*(ye/L+the)
                elif usage=="reanchored": c=-(2*v/L)*(y/L+th)
                pend.append((t+exec_delay,c))
        while pend and pend[0][0]<=t+1e-9: cmd=pend.pop(0)[1]
        w = cmd if lag<=0 else w+(cmd-w)*(1-np.exp(-dt/lag))
        y+=v*th*dt; th+=w*dt
        m=abs(y)+abs(th)
        if m>1e6 or m<1e-12:
            logs.append(np.log(m/1e-3)); f=1e-3/m; y*=f; th*=f; w*=f; cmd*=f
            pend=[(a,b*f) for a,b in pend]
            if busy is not None: busy=(busy[0],busy[1]*f,busy[2]*f)
            if ans is not None:
                for k in ("yo","tho","ya","tha"):
                    if k in ans: ans[k]*=f
            if "held" in dir(): held*=f
    m=abs(y)+abs(th)
    return (sum(logs)+np.log(m/1e-3))/T
def critical(usage,L,**k):
    ds=np.arange(0.02,3.01,0.1)
    prev=None
    for d in ds:
        g=growth(usage,L,d,**k)
        if g>0:
            return round(float(d),2)
    return None
def ideal(L,v=0.5):
    # answers at every instant, command at every instant: pure dead time
    def g(d):
        dt=0.002; n=int(120/dt); k=max(1,int(round(d/dt))); y=np.zeros(n); th=np.zeros(n); y[:k+1]=1e-3
        for i in range(k,n-1):
            w=-(2*v/L)*(y[i-k]/L+th[i-k]); y[i+1]=y[i]+v*th[i]*dt; th[i+1]=th[i]+w*dt
            if abs(y[i+1])>1e6: return 1
        a=np.abs(y[n//2:3*n//4]).max(); b=np.abs(y[3*n//4:]).max(); return b/a-1
    lo,hi=0.05,3.0
    for _ in range(14):
        m=(lo+hi)/2
        if g(m)>0: hi=m
        else: lo=m
    return round(lo,3)
print("ideal critical dead time L=0.6",ideal(0.6),"L=1.0",ideal(1.0),"L=1.5",ideal(1.5))
for lag in (0.0,0.15):
    for usage in ("hold","arrival","reanchored"):
        print("lag",lag,usage,{L:critical(usage,L,lag=lag) for L in (0.4,0.6,1.0,1.5)})
