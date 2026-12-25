"""REAL public data. Full relative-rotation discrepancy between our LIO (MID-360) and DLIO(Hesai) after fitting the constant mount rotation."""
import numpy as np
from scipy.spatial.transform import Rotation as Ro, Slerp
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/lio2_HAUS-1.npz'); G=np.load('/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/out/gt_small.npz')
tl,T=z['t'],z['T']; td=G['dlio_t']; qd=G['dlio_q']; best=None
for off in np.arange(-0.06,0.061,0.01):
    a,b=max(tl[0],td[0])+1,min(tl[-1],td[-1])-1; tt=np.arange(a,b,0.1)
    Rl=Slerp(tl,Ro.from_matrix(T[:,:3,:3]))(tt); Rd=Slerp(td,Ro.from_quat(qd))(np.clip(tt+off,td[0],td[-1]))
    n=20; dl=Rl[:-n].inv()*Rl[n:]; dd=Rd[:-n].inv()*Rd[n:]; X,_=Ro.align_vectors(dl.as_rotvec(),dd.as_rotvec())
    e=np.degrees((dl.inv()*X*dd*X.inv()).magnitude()); s=np.median(e)
    if best is None or s<best[0]: best=(s,off,X)
s,off,X=best; print('best time offset s',round(off,3),'mount fit median residual deg',round(s,3))
Rd=Slerp(td,Ro.from_quat(qd))(np.clip(tt+off,td[0],td[-1]))
for tau in (0.5,1,2,5,10):
    n=int(tau/0.1); dl=Rl[:-n].inv()*Rl[n:]; dd=Rd[:-n].inv()*Rd[n:]; e=np.degrees((dl.inv()*X*dd*X.inv()).magnitude())
    print(f'tau {tau:4}s rot diff deg p50/p95/p99 {np.median(e):.3f} {np.percentile(e,95):.3f} {np.percentile(e,99):.3f} -> at 3 m p95 {3e3*np.radians(np.percentile(e,95)):.0f} mm')
