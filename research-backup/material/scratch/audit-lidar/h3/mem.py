"""H3. Growth of the ORIGINAL LocalMap and Aggregate: cells, voxels and resident memory vs path and time. usage: data traj.npz"""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B]
from harness import *; import gc
data,traj,st=sys.argv[1],sys.argv[2],float(sys.argv[3]); a=Flight(data,st,0.0); T=np.load(traj); R,t,v=T['Rf'],T['tf'],T['vf']; path=np.r_[0,np.cumsum(np.linalg.norm(np.diff(t,axis=0),axis=1))]
S=surfel(); rng=np.random.default_rng(0); gc.collect(); r0=rss_mb(); m=S.Map(.18); rows=[]
for i in range(len(a.ts)):
    if i and not(i<10 or a.centers[i]>st-2 or not i%12): continue
    f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); us=np.flatnonzero((d>.38**2)&(d<19**2)); s=us if i==0 else rng.choice(us,min(2600,len(us)),replace=False); x,tau=a.compensate(i,f[s],R[i]); m.add(x@R[i].T+t[i]+tau[:,None]*v[i]); rows.append((a.centers[i],path[i],m.count(),rss_mb()-r0))
rows=np.array(rows); print(f'LocalMap: cells {int(rows[-1,2])}, RSS +{rows[-1,3]:.1f} MB (includes reserve/python), path {path[-1]:.0f} m, {a.centers[-1]:.0f} s')
gc.collect(); r1=rss_mb(); g=S.Aggregate(.025); out=[]
for i in range(len(a.ts)):
    f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); k=(d>.38**2)&(d<22**2); x,tau=a.compensate(i,f[k],R[i]); p=x@R[i].T+t[i]+tau[:,None]*v[i]; g.add(np.c_[p,np.zeros(len(p))],i)
    if i%50==0: out.append((a.centers[i],path[i],g.count(),rss_mb()-r1))
out=np.array(out); print(f'Aggregate 2.5 cm: voxels {g.count()}, RSS +{rss_mb()-r1:.0f} MB, bytes/voxel {1e6*(rss_mb()-r1)/g.count():.0f}')
mv=np.flatnonzero(path>0.3)[0]; t0=a.centers[mv]
for nm,z in (('surfel cells',rows),('2.5 cm voxels',out)):
    q=z[z[:,0]>t0]; h=len(q)//2; print(f'  {nm}: moving part overall {(q[-1,2]-q[0,2])/(q[-1,1]-q[0,1]):.0f}/m, {(q[-1,2]-q[0,2])/(q[-1,0]-q[0,0])*60:.0f}/min; first half {(q[h,2]-q[0,2])/(q[h,1]-q[0,1]):.0f}/m, second half {(q[-1,2]-q[h,2])/max(q[-1,1]-q[h,1],1e-9):.0f}/m')
np.savez(f'{B}/out/mem_{pathlib.Path(data).name}.npz',cells=rows,vox=out)
