"""H1. Same operations as estimate.solve() forward, instrumented. usage: data stationary height [npoints]"""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B]
from harness import *; import time
from scipy.spatial.transform import Rotation
C=time.process_time; W=time.perf_counter
def run(a,h,npoints):
    n=len(a.ts); rng=np.random.default_rng(511); ref=surfel().Map(.18); R,t,v=a.first_R,np.array([0,0,float(h)]),np.zeros(3); rec=np.zeros((n,9)); Rs=np.zeros((n,3,3)); ts=np.zeros((n,3))
    for i in range(n):
        w0=W(); c0=C(); f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); us=np.flatnonzero((d>.38**2)&(d<19**2)); s=rng.choice(us,min(npoints,len(us)),replace=False); fs=f[s]; c1=C()
        if i:
            dt=a.centers[i]-a.centers[i-1]; R,dv,dp=a.preintegrate(i-1,i,R); R=Rotation.from_matrix(R).as_matrix(); t=t+v*dt+dp; v=v+dv
        prior=t.copy(); xyz,tau=a.compensate(i,fs,R); c2=C(); K=0
        if i:
            for it in range(6):
                q=xyz+tau[:,None]*(v@R); step,m,g,e,H=ref.solve(q,R,t,.25 if it<2 else .194,(.047,.031,.022)[min(it,2)],.8); R=Rotation.from_rotvec(step[:3]).as_matrix()@R; t=t+step[3:]; K+=1
                if np.linalg.norm(step[:3])<.00015 and np.linalg.norm(step[3:])<.0004: break
            v=v+(t-prior)/dt*.72
        else: ref.add(a.compensate(i,f[us],R)[0]@R.T+t)
        c3=C()
        if i<10 or a.centers[i]>a.stationary_s-2 or not i%12: ref.add(xyz@R.T+t+tau[:,None]*v)
        c4=C(); w4=W(); Rs[i],ts[i]=R,t; rec[i]=[c1-c0,c2-c1,c3-c2,c4-c3,c4-c0,w4-w0,K,ref.count(),rss_mb()]
    return rec,Rs,ts
if __name__=='__main__':
    data,st,h=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]); c=C(); a=Flight(data,st,0.0); c_init=C()-c
    for N in ([int(x) for x in sys.argv[4].split(',')] if len(sys.argv)>4 else [2600]):
        rec,Rs,ts=run(a,h,N); mv=rec[int(st*10)+5:]; p=lambda x: '/'.join('%.1f'%v for v in np.percentile(1e3*x,[50,95,99,100]))
        print(f'{pathlib.Path(data).name} N={N}: frames {len(rec)}, raw pts/frame {a.index[:,2].mean():.0f}; CPU ms p50/p95/p99/max total {p(mv[:,4])} | read+select {p(mv[:,0])} | IMU+deskew {p(mv[:,1])} | match+solve {p(mv[:,2])} | insert {p(mv[:,3])} | wall {p(mv[:,5])} | iters mean {mv[:,6].mean():.2f} | cells end {int(rec[-1,7])} | Flight init CPU s {c_init:.2f}',flush=True)
        np.savez(f'{B}/out/prof_{pathlib.Path(data).name}_{N}.npz',rec=rec,Rs=Rs,ts=ts,times=a.centers)
