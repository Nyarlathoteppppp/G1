# For every accepted pose: how much of the live scan contradicts the stored map?
import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime import _core
from realtime.runtime.map_server import MapServer
from realtime.config import g1
from realtime.geometry import inv, transform, rotation_angle, make, rot
from realtime.mapping.backend import _level
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'
q=np.load(O+'queries.npz'); at=np.concatenate([[0],np.cumsum(q['n'])]); R=np.load(O+'try.npy')
out=[]
import pickle
for m in sorted(set(R[:,0].astype(int))):
    s=MapServer.load(g1.core_config(),O+f'map{m}'); b=s.backend; Tm=np.load(O+f'map{m}_truth.npz')['T_true_map']
    b.start_session(); state,esdf,origin=s.grid.snapshot(); cell=s.grid.cell
    for r in R[(R[:,0]==m)&(R[:,3]>0)]:
        i=int(r[1]); T=q['T'][i]; c=q['cloud'][at[i]:at[i+1]]
        D=make(rot('z',0.7*i),[3.*np.sin(i),2.*np.cos(i),0.0])
        z=b.relocalize(c,D@T); P=z.T_map_imu
        p=transform(P,c); g=b._ground_height(transform(_level(D@T),c))+P[2,3]
        h=p[:,2]-g; u=p[(h>0.35)&(h<2.2)]
        u=_core.voxel_filter(u.astype(np.float32),0.25)
        eye=P[:3,3]
        blocked=np.mean([not s.color.sees(eye,x.astype(float),0.45,3) for x in u])
        k=np.floor((u[:,:2]-origin)/cell).astype(int); ok=(k>=0).all(1)&(k[:,0]<state.shape[1])&(k[:,1]<state.shape[0])
        st=np.full(len(u),0); es=np.zeros(len(u)); st[ok]=state[k[ok,1],k[ok,0]]; es[ok]=esdf[k[ok,1],k[ok,0]]
        free=np.mean((st==1)&(es>0.25)); unk=np.mean(st==0)
        good=r[6]<0.3 and r[7]<0.1
        out.append((m,i,r[2],good,r[4],r[5],blocked,free,unk,len(u)))
A=np.array(out,float); np.save(O+'contra.npy',A)
g=A[:,3]>0
for name,k in (('inlier',4),('margin',None),('blocked rays',6),('points in free space',7),('points in unknown',8)):
    v=A[:,4]-A[:,5] if k is None else A[:,k]
    print(f"{name:22s} right: p5 {np.percentile(v[g],5):.3f} p50 {np.median(v[g]):.3f} p95 {np.percentile(v[g],95):.3f} max {v[g].max():.3f}   wrong: min {v[~g].min():.3f} p5 {np.percentile(v[~g],5):.3f} p50 {np.median(v[~g]):.3f} p95 {np.percentile(v[~g],95):.3f} max {v[~g].max():.3f}")
