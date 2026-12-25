import sys; sys.path.insert(0,'/home/user/work/calibration')
from p2 import *; import realtime.calibration.pairs as pp
ref=CameraCalibration.of(c); pc=build(.7); pc.link(ref)
for k in pc.keyframes: k.partners=k.partners[:3]
pc.prepare(ref,2)
d=np.r_[.0087,-.0087,.0087,.03,.03,-.03,.02,0]
for mode in (0,1,2):
    pp.MODE=mode
    for name,l,x in (('big',3,ref.plus(d)),('small',2,ref.plus(d*.2)),('small',0,ref.plus(d*.1))):
        pc.prepare(x,l); s0=pc.sums(ref,l); t=time.perf_counter(); s=pc.sums(x,l); el=time.perf_counter()-t; f=slice(0,7)
        H=sum(q.H for q in s)[f,f]; b=(sum(q.b_vec for q in s)-sum(q.b_vec for q in s0))[f]
        print(mode,name,l,'corrected fraction',-np.linalg.solve(H,b)/x.minus(ref)[f],'eig',np.linalg.eigvalsh(H)[:2],'%.1fms/pair'%(el/len(s)*1e3),flush=True)
