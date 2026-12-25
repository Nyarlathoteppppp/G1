"""REAL public data (GrandTour ANYmal, inverted MID-360 + built-in IMU, NOT a G1). How big is the pose-increment term when a stale
prediction is re-anchored with LiDAR-inertial odometry? Position reference: Leica prism (total station). Rotation reference: DLIO+Hesai (another LIO, not ground truth)."""
import numpy as np
from scipy.spatial.transform import Rotation as Ro, Slerp
np.set_printoptions(precision=2,suppress=True,linewidth=160)
import glob
def rpe_pos(f):
    z=np.load(f); t=z['prism_t']; e=z['prism_est']; g=z['prism_gt']; out=[]
    for tau in (0.5,1,2,5,10):
        j=np.searchsorted(t,t+tau); ok=(j<len(t)); ii=np.nonzero(ok)[0]; jj=j[ok]; k=np.abs(t[jj]-t[ii]-tau)<0.1; ii,jj=ii[k],jj[k]
        d=np.linalg.norm((e[jj]-e[ii])-(g[jj]-g[ii]),axis=1); m=np.linalg.norm(g[jj]-g[ii],axis=1); mv=m>0.2*tau
        out.append((tau,mv.sum(),1e3*np.median(d[mv]),1e3*np.percentile(d[mv],95),1e3*np.percentile(d[mv],99)))
    return np.array(out)
for f in ['/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz']+sorted(glob.glob('/tmp/claude-0/s/952302915169/scratchpad/lio_2024-*.npz')):
    print(f.split('/')[-1],'\n tau s, n moving, |d pos err| mm p50 p95 p99'); print(rpe_pos(f))
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); G=np.load('/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/out/gt_small.npz')
tl,T=z['t'],z['T']; td=G['dlio_t']; qd=G['dlio_q']; print('time ranges',tl[:2],td[:2],G['prism_t'][:2],z['prism_t'][:2])
off=0 if tl[0]>1e9 else G['prism_t'][0]-z['prism_t'][0]; tl=tl+off
a,b=max(tl[0],td[0])+1,min(tl[-1],td[-1])-1; tt=np.arange(a,b,0.1); Rl=Slerp(tl,Ro.from_matrix(T[:,:3,:3]))(tt); Rd=Slerp(td,Ro.from_quat(qd))(tt)
for tau in (0.5,1,2,5,10):
    n=int(tau/0.1); dl=Rl[:-n].inv()*Rl[n:]; dd=Rd[:-n].inv()*Rd[n:]
    # constant mount rotation X between the two body frames: compare rotation angles only (invariant to X) and also after fitting X
    al=np.degrees(dl.magnitude()); ad=np.degrees(dd.magnitude()); e=np.abs(al-ad); print(f'tau {tau:4}s  |angle diff| deg p50/p95/p99  {np.median(e):.3f} {np.percentile(e,95):.3f} {np.percentile(e,99):.3f}   -> lateral error at 3 m ahead p95 {3e3*np.radians(np.percentile(e,95)):.1f} mm')
