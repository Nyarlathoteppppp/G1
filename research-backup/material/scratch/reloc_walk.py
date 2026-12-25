# If a match from one place is only taken as a hypothesis: what do the next places on a walk say about it?
import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.runtime.map_server import MapServer
from realtime.mapping.consistency import ConsistencyCheck
from realtime.config import g1
from realtime.geometry import inv, transform, rotation_angle, make, rot
from realtime.simulation.world import SCENES
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'; rng=np.random.default_rng(1)
w=SCENES['office'](); sc,_=w.scene()
def visible(a,b):
    d=b-a; n=np.linalg.norm(d); r,_,_=sc.cast(a[None].astype(np.float32),(d/n)[None].astype(np.float32),50.0); return r[0]>n-0.05
res=[]
for name in ('queries','queries_changed'):
    q=np.load(O+name+'.npz'); at=np.concatenate([[0],np.cumsum(q['n'])]); P=q['T'][:,:3,3]
    vis=np.array([[a!=b and 1.0<np.linalg.norm(P[a]-P[b])<3.0 and visible(P[a].copy(),P[b].copy()) for b in range(len(P))] for a in range(len(P))])
    for m in (0,1,2,3):
        s=MapServer.load(g1.core_config(),O+f'map{m}'); b=s.backend; b.start_session(); check=ConsistencyCheck(s.grid,s.color); check.cfg.allowed=0.0; check.cfg.allowed_share=1.0
        Tm=np.load(O+f'map{m}_truth.npz')['T_true_map']
        # wrong hypotheses: the flips found without the check, for every query; right ones: the truth
        hyp=[(i,inv(Tm),True) for i in range(0,120,4)]
        R0=np.load(O+'try.npy'); 
        for r in R0[(R0[:,0]==m)&(R0[:,3]>0)&~((R0[:,6]<0.3)&(R0[:,7]<0.1))]:
            i=int(r[1]); q0=np.load(O+'queries.npz') if name!='queries' else q; a0=np.concatenate([[0],np.cumsum(q0['n'])]); c=q0['cloud'][a0[i]:a0[i+1]]
            z=b.relocalize(c,q['T'][i]); hyp.append((i,z.T_map_imu@inv(q['T'][i]),False))
        g=np.array([(*k.T_map_imu[:2,3],k.T_map_imu[2,3]) for k in b.keyframes]); _,_,_,grounds,_=b._reference_bev if b._reference_bev is not None else (0,0,0,None,0)
        for i,H,good in hyp:
            chain=[i]
            while len(chain)<4:
                n=[k for k in np.flatnonzero(vis[chain[-1]]) if all(np.linalg.norm(P[k]-P[o])>1.0 for o in chain)]
                if not n: break
                chain.append(int(rng.choice(n)))
            tot=np.zeros(2); row=[]
            for k in chain:
                T=H@q['T'][k]; gz=(transform(H,np.array([[P[k][0],P[k][1],0.0]]))[0,2])
                z=check(T,q['cloud'][at[k]:at[k+1]],gz); tot+=[z.conflict,z.common]; row.append((z.conflict/max(z.common,0.5), tot[0]/max(tot[1],0.5), z.common))
            res.append((name,m,good,row))
for name in ('queries','queries_changed'):
    for good in (True,False):
        r=[x[3] for x in res if x[0]==name and x[2]==good]
        for n in range(4):
            v=np.array([x[n][1] for x in r if len(x)>n])
            print(f"{name:16s} {'right' if good else 'wrong'} after {n+1} places: n {len(v):3d}  share min {v.min():.3f} p5 {np.percentile(v,5):.3f} p50 {np.median(v):.3f} p95 {np.percentile(v,95):.3f} max {v.max():.3f}")
