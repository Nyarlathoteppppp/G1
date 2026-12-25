"""H3. A chair is present for the first 20 s then removed for 60 s; robot stands still. ORIGINAL aggregate() + grid_from_points(). SYNTHETIC"""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/sim',B+'/src']
from harness import *; import scenes
from gen import Traj, make
from scipy.spatial.transform import Rotation
R0=Rotation.from_euler('xyz',[np.pi,0.0511,0]).as_matrix(); n=41000; tr=Traj(np.arange(n)*.002,np.repeat(R0[None],n,0),np.repeat([[1.2,1.3,1.236]],n,0)); ch=(3.0,1.6,0.7); base=scenes.office(); wc=scenes.office(with_chair=ch); D=f'{B}/data/syn_chair'
import pathlib,shutil; shutil.rmtree(D,ignore_errors=True); make(D,tr,base,sig_r=.02,sig_a=.1,boxes_fn=lambda ts: wc if ts<20 else base)
a=Flight(D,6,0.0); g=np.load(D+'/gt.npz'); R=g['R'].copy(); p=g['p']-np.array([0,0,0]); v=np.zeros_like(p)
out=aggregate(a,surfel(),dict(R=R,t=p,v=v)) if False else None
S=surfel(); ag=S.Aggregate(.025); hist=[]
for i in range(len(a.ts)):
    f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); k=(d>.38**2)&(d<22**2); x,tau=a.compensate(i,f[k],R[i]); q=x@R[i].T+p[i]; ag.add(np.c_[q,np.zeros(len(q))],i)
    if i in (199,300,500,799): c=ag.get(); s=c[c[:,5]>=4]; b=(np.abs(s[:,0]-ch[0])<.4)&(np.abs(s[:,1]-ch[1])<.4)&(s[:,2]>.10)&(s[:,2]<1.1); hist.append((i/10,int(b.sum())))
print('voxels (support>=4) in the chair volume at t =',hist,' chair removed at t=20.0 s')
