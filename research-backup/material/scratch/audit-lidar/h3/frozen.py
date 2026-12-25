"""H3. Fraction of frozen surfels, and what a frozen surfel does when geometry changes."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2']
from harness import *; import surfel2
for data,traj,st in ((f'{B}/data/gt1114',f'{B}/out/gt1114_traj_d0.npz',3.5),(f'{B}/data/syn_office20',f'{B}/out/syn_office20_traj.npz',6)):
    a=Flight(data,st,0.0); T=np.load(traj); R,t,v=T['Rf'],T['tf'],T['vf']; rng=np.random.default_rng(511); m=surfel2.Map(.18); first={}
    for i in range(len(a.ts)):
        if i and not(i<10 or a.centers[i]>st-2 or not i%12): continue
        f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); us=np.flatnonzero((d>.38**2)&(d<19**2)); s=us if i==0 else rng.choice(us,min(2600,len(us)),replace=False); x,tau=a.compensate(i,f[s],R[i]); m.add(x@R[i].T+t[i]+tau[:,None]*v[i])
        if i in (int(st*10),int(st*10)+100): D=m.dump(); near=np.linalg.norm(D[:,:3]-t[i],axis=1)<4; print(f'   {pathlib.Path(data).name}: t={a.centers[i]:.0f} s frozen cells {int((D[:,8]>=480).sum())}/{len(D)}; within 4 m {100*(D[near,8]>=480).mean():.0f}%')
    m.refresh_all(); D=m.dump(); ok=D[:,7]>0; print(f'{pathlib.Path(data).name}: end: cells {len(D)}, usable planes {int(ok.sum())}, frozen {int((D[:,8]>=480).sum())} ({100*(D[ok,8]>=480).mean():.0f}% of usable planes)')
rng=np.random.default_rng(0); m=surfel2.Map(.18); pl=lambda z,n: np.c_[rng.uniform(.0,.18,(n,2)),z+rng.normal(0,.006,n)]
m.add(pl(.05,480)); d=m.dump()[0]; print('one cell, 480 points on a surface at z=0.050 -> mean z %.3f'%d[2]); m.add(pl(.12,5000)); d=m.dump()[0]; print('then the surface moves to z=0.120 and 5000 new points arrive -> mean z %.3f, count %d'%(d[2],d[8]))
