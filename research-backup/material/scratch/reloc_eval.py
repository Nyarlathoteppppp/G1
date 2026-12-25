import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, time
from realtime.runtime.map_server import MapServer
from realtime.mapping.consistency import ConsistencyCheck
from realtime.config import g1
from realtime.geometry import inv, transform, rotation_angle, make, rot
from realtime.simulation.world import SCENES
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'
name=sys.argv[1]; maps=[int(v) for v in sys.argv[2:]]
q=np.load(O+name+'.npz'); at=np.concatenate([[0],np.cumsum(q['n'])]); w=SCENES['office'](); sc,_=w.scene()
def visible(a,b):
    d=b-a; n=np.linalg.norm(d); r,_,_=sc.cast(a[None].astype(np.float32),(d/n)[None].astype(np.float32),50.0); return r[0]>n-0.05
rows=[]; ms=[]
for m in maps:
    s=MapServer.load(g1.core_config(),O+f'map{m}'); b=s.backend; b.start_session(); check=ConsistencyCheck(s.grid,s.color)
    Tm=np.load(O+f'map{m}_truth.npz')['T_true_map']; kf=np.array([transform(Tm,k.T_map_imu[:3,3][None])[0] for k in b.keyframes])
    for i,T in enumerate(q['T']):
        c=q['cloud'][at[i]:at[i+1]]; D=make(rot('z',0.7*i),[3.*np.sin(i),2.*np.cos(i),0.0])
        t=time.perf_counter(); r=b.relocalize(c,D@T,check=check); ms.append(1e3*(time.perf_counter()-t))
        E=inv(inv(Tm)@T)@r.T_map_imu; e,a=np.linalg.norm(E[:3,3]),rotation_angle(E[:3,:3]); p=T[:3,3]
        d=[np.linalg.norm(k-p) for k in kf if visible(p.copy(),k.copy())]
        rows.append((m,i,min(d,default=99.),r.ok,r.inlier_ratio,r.runner_up,e,a,r.refused,-1 if r.place is None else r.place.conflict,-1 if r.place is None else r.place.common))
R=np.array(rows,float); np.save(O+f'eval_{name}.npy',R); near=R[:,2]; ok=R[:,3]>0; good=(R[:,6]<0.3)&(R[:,7]<0.1)
print(name,'maps',maps,'ms per query p50 %.0f max %.0f'%(np.median(ms),max(ms)))
for lo,hi in ((0,1),(1,2),(2,4),(4,50),(50,100)):
    s=(near>=lo)&(near<hi); print(f'nearest visible keyframe {lo:>3}-{hi:<3} m: n {s.sum():4d} accepted {(ok&s).sum():4d} wrong {(ok&~good&s).sum():3d}')
for r in R[ok&~good]: print('wrong: map %d query %d near %.1f inlier %.3f runner-up %.3f err %.2f m %.2f rad refused %d conflict %.2f common %.2f'%tuple(r))
