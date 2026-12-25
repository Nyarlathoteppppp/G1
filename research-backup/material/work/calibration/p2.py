import sys; sys.path.insert(0,'/home/user/work/calibration')
from explore import *; from realtime import _core
from realtime.calibration.pairs import *; from realtime.calibration.state import *
np.set_printoptions(precision=2,suppress=True,linewidth=200)
cam=sys.argv[1]; t0,t1=float(sys.argv[2]),float(sys.argv[3])
c,st,im=images(cam,.5); base=M.imu()[0,0]
lio,S=lio_all(int(t1*10)+25); ts=np.array([s[0] for s in S])
def build(step=.4):
    pc=PairCalibrator(c,lio); last=-9
    for k in np.nonzero((st>base+t0)&(st<base+t1))[0]:
        if st[k]-last<step: continue
        last=st[k]; j=np.nonzero(np.abs(ts-st[k])<1.0)[0]
        pc.add(np.asarray(im[k]),st[k],thin(np.concatenate([S[q][1] for q in j]),.03))
    return pc
def solve(pc,x0,levels=((3,4),(2,4),(1,4),(0,3)),free=7,verbose=False,ref=None):
    x=x0; P=np.diag(1/np.r_[np.full(3,.05),np.full(3,.05),.03,.01]**2); hist=[]
    for l,n in levels:
        pc.prepare(x,l)
        for _ in range(n):
            s=pc.sums(x,l); H=sum(q.H for q in s)+P; b=sum(q.b_vec for q in s)+P@x.minus(x0)
            d=np.zeros(8); d[:free]=-np.linalg.solve(H[:free,:free],b[:free]); x=x.plus(d)
            if verbose: print(l,(x.minus(ref)*DISPLAY_UNITS),'n',len(s),'rms %.4f'%np.median([q.rms for q in s]),flush=True)
    G=np.zeros((8,8))
    cl={}
    for q in s: cl[max(q.a,q.b)]=cl.get(max(q.a,q.b),0)+q.b_vec
    for g in cl.values(): G+=np.outer(g,g)
    f=slice(0,free); Hi=np.linalg.inv(H[f,f]); sd=np.sqrt(np.diag(Hi@G[f,f]@Hi)); return x,sd,np.sqrt(np.diag(Hi))
if __name__=='__main__':
    ref=CameraCalibration.of(c); t=time.perf_counter(); pc=build(); print('kf',len(pc.keyframes),time.perf_counter()-t)
    t=time.perf_counter(); pc.link(ref); print('link',time.perf_counter()-t, np.mean([len(k.partners) for k in pc.keyframes]))
    # numeric jacobian check
    i=len(pc.keyframes)-1; j=pc.keyframes[i].partners[0]; pc._prepare(i,ref,1)
    U=[]
    r0,J=pc.residuals(i,j,ref,1)
    for a in range(8):
        h=np.eye(8)[a]*(1e-4 if a!=6 else 1e-4); rp=pc.residuals(i,j,ref.plus(h),1)[0]; rm=pc.residuals(i,j,ref.plus(-h),1)[0]
        U.append(np.corrcoef((rp-rm)/2e-4,J[:,a])[0,1] if len(rp)==len(rm)==len(r0) else np.nan); 
    print('jac corr',np.array(U))
    for d in (np.zeros(8),np.r_[.0175,-.0175,.0175,.03,.03,-.03,.02,0]):
        t=time.perf_counter(); x,sd,nv=solve(pc,ref.plus(d),verbose=True,ref=ref); print('final',x.minus(ref)*DISPLAY_UNITS,'sand',sd*DISPLAY_UNITS[:7],'naive',nv*DISPLAY_UNITS[:7],'%.1fs'%(time.perf_counter()-t),flush=True)
