import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, time
from scipy import ndimage
from scipy.spatial import cKDTree
from realtime.runtime.map_server import MapServer
from realtime.config import g1
from realtime.geometry import inv, transform, make, rot
from realtime.mapping.backend import _level
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'
q=np.load(O+'queries.npz'); at=np.concatenate([[0],np.cumsum(q['n'])]); R=np.load(O+'try.npy')
out=[]; ts=[]
for m in sorted(set(R[:,0].astype(int))):
    s=MapServer.load(g1.core_config(),O+f'map{m}'); b=s.backend; b.start_session(); state,esdf,origin=s.grid.snapshot(); cell=s.grid.cell
    for r in R[(R[:,0]==m)&(R[:,3]>0)]:
        i=int(r[1]); T=q['T'][i]; c=q['cloud'][at[i]:at[i+1]]
        D=make(rot('z',0.7*i),[3.*np.sin(i),2.*np.cos(i),0.0])
        P=b.relocalize(c,D@T).T_map_imu
        t=time.perf_counter()
        p=transform(P,c).astype(np.float32); g=b._ground_height(transform(_level(D@T),c))+P[2,3]
        h=p[:,2]-g; u=p[(h>0.35)&(h<2.2)]; eye=P[:3,3]
        k=np.floor((u[:,:2]-origin)/cell).astype(int); ok=(k>=0).all(1)&(k[:,0]<state.shape[1])&(k[:,1]<state.shape[0]); k=k[ok]
        occ=np.zeros(state.shape,int); np.add.at(occ,(k[:,1],k[:,0]),1)
        A=((occ>=2)&(state==1)&(esdf>0.15)).sum()*cell
        agree=((occ>=2)&(state>=1)&(esdf<0.2)).sum()*cell
        d=s.color.first_solid(eye,u,0.45,3); hit=d>0.6
        w=eye+(u[hit]-eye)*(d[hit]/np.linalg.norm(u[hit]-eye,axis=1))[:,None] if hit.any() else np.zeros((0,3))
        res=[]
        for near in (0.15,0.25,0.35):
            far=cKDTree(p).query(w,distance_upper_bound=near)[0]>near if len(w) else np.zeros(0,bool)
            z=np.floor((w[far][:,:2]-origin)/cell).astype(int); miss=np.zeros(state.shape,int); np.add.at(miss,(z[:,1],z[:,0]),1)
            res+=[(miss>=2).sum()*cell]
        ts.append(time.perf_counter()-t)
        out.append([m,i,r[2],r[6]<0.3 and r[7]<0.1,A,agree,*res])
X=np.array(out,float); np.save(O+'both.npy',X); g=X[:,3]>0
print('ms',np.median(ts)*1e3)
for name,v in (('structure in free',X[:,4]),('agreeing',X[:,5]),('missing .15',X[:,6]),('missing .25',X[:,7]),('missing .35',X[:,8]),('sum .25',X[:,4]+X[:,7]),('ratio .25',(X[:,4]+X[:,7])/X[:,5])):
    print(f"{name:20s} right: p50 {np.median(v[g]):.3f} p95 {np.percentile(v[g],95):.3f} p99 {np.percentile(v[g],99):.3f} max {v[g].max():.3f}   wrong: min {v[~g].min():.3f} p5 {np.percentile(v[~g],5):.3f} p50 {np.median(v[~g]):.3f} max {v[~g].max():.3f}")
