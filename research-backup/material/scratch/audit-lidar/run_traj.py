"""forward / reverse / combined trajectories with ORIGINAL code. usage: data stationary height delay_ms out.npz"""
import sys, time, pathlib; sys.path.insert(0,str(pathlib.Path(__file__).parent))
from harness import *
d,st,h,dl,out=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),float(sys.argv[4]),sys.argv[5]
rev = len(sys.argv)<7 or sys.argv[6]!='fwd'
a=Flight(d,st,dl); m=surfel()
t0=time.monotonic(); f=solve(a,m,h,2600,0.18); t1=time.monotonic()
res=dict(times=a.centers,Rf=f['R'],tf=f['t'],vf=f['v'],df=f['diag'],bias=a.bias,first_R=a.first_R,t_fwd=t1-t0)
if rev:
    r=solve(a,m,h,3200,0.18,True); t2=time.monotonic(); c=combine(f,r,st)
    res.update(Rr=r['R'],tr=r['t'],vr=r['v'],dr=r['diag'],Rc=c['R'],tc=c['t'],vc=c['v'],pos_diff=c['pos_diff'],ang_diff=c['ang_diff'],t_rev=t2-t1)
np.savez(out,**res); print('fwd s',t1-t0,'per frame ms',1e3*(t1-t0)/len(a.ts))
