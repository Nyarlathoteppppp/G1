import sys; sys.path.insert(0,'/home/user/work/calibration')
from explore import *; from realtime import _core
cam=sys.argv[1]; t0,t1=float(sys.argv[2]),float(sys.argv[3]); voxel=float(sys.argv[4])
c,st,im=images(cam,.5); base=M.imu()[0,0]
lio,S=lio_all(int(t1*10)+15); lio_t=np.array([s[0] for s in S])
def pert(T,d):
    T=T.copy(); T[:3,3]+=T[:3,:3]@d[3:6]; T[:3,:3]=T[:3,:3]@Ro.from_rotvec(d[:3]).as_matrix(); return T
def run(d):
    cfg=_core.ColorMapConfig(); cfg.voxel=voxel; cfg.calibration_samples=3000
    m=_core.ColorMap(cfg); cc=core_camera(c); cp=replace(c,T_imu_cam=pert(c.T_imu_cam,d)); k=np.searchsorted(st,base+t0)
    H=np.zeros((8,8)); b=np.zeros(8); C=0; N=0; Bs=[]; res=[]
    for n,(t,x) in enumerate(S):
        if t<base+t0: continue
        if t>base+t1: break
        m.insert(x,0,n+1)
        while st[k]+d[6]<=t:
            q=camera_motion(lio,cp,float(st[k])+d[6]); m.calibration_sums(True)
            s=m.integrate(np.asarray(im[k]),cc,q[0],q[1],q[2],0,d[7]); h,bb,co,cnt=m.calibration_sums(True); k+=1; res.append(s.residual_median)
            if t>base+t0+3: H+=h;b+=bb;C+=co;N+=cnt;Bs.append(bb)
    x=-np.linalg.solve(H+np.diag([1e0]*3+[1e0]*3+[1e0,1e2]),b); B=np.array(Bs); Hi=np.linalg.inv(H)
    sd=np.sqrt(np.diag(Hi@(B.T@B)@Hi)); sd0=np.sqrt(np.diag(Hi)*C/N)
    H7=H[:7,:7]; x7=-np.linalg.solve(H7,b[:7])
    return x,x7,sd,sd0,C/N,N,np.median(res)
u=np.r_[np.ones(3)*180/np.pi,np.ones(3)*100,1e3,1e3]
np.set_printoptions(precision=2,suppress=True,linewidth=200)
print('order: rot deg xyz(cam), trans cm, dt ms, readout ms')
for d in [np.zeros(8)]+[np.eye(8)[i]*s for i,s in ((0,.0087),(1,.0087),(2,.0087),(3,.03),(4,.03),(5,.03),(6,.02))]:
    t=time.perf_counter(); x,x7,sd,sd0,cost,N,rm=run(d)
    print('inj',d*u,'est8',x*u,'est7',x7*u[:7],'cost %.3f rm %.4f %.1fs'%(cost,rm,time.perf_counter()-t),flush=True)
    if not d.any(): print('sand',sd*u,'naive',sd0*u)
