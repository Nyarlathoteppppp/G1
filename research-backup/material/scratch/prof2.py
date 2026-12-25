import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime import _core
from realtime.benchmarks.degeneracy import corridor
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.config import g1
from realtime.simulation.synthetic import walk
from realtime.localization.leg_odometry import LegConfig
from realtime.geometry import inv
scene=sys.argv[1]; sec=float(sys.argv[2])
run=walk(corridor(scene),sec,seed=int(sys.argv[3]) if len(sys.argv)>3 else 0)
np.set_printoptions(precision=2,suppress=True,linewidth=200)
for over in sys.argv[4:]:
    cfg=apply_overrides(g1.core_config().lio,[x for x in over.split(',') if x])
    lio=_core.Lio(cfg); k=0; rng=np.random.default_rng(0); out=[]; A=None; E=[]; ms=[]
    for i,(scan,T) in enumerate(zip(run.scans,run.truth)):
        j=np.searchsorted(run.imu[:,0],scan.t_end+.006); lio.add_imu_batch(run.imu[k:j]); k=j
        a=min(len(run.velocity)-1,np.searchsorted(run.velocity[:,0],scan.t_end)); v=run.velocity[max(0,a-10):a+1,1:].mean(0)*1.03+rng.normal(0,.05,3)
        lio.add_velocity(scan.t_end,v,LegConfig().sigma+LegConfig().sigma_scale*float(np.linalg.norm(v)))
        r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time)
        if r.just_levelled: A=T@inv(np.asarray(r.T_world_imu))
        if A is None or not r.ok: continue
        e=(A@np.asarray(r.T_world_imu))[:3,3]-T[:3,3]; E.append(np.linalg.norm(e)); ms.append(r.ms_match)
        if i>50: out+= [(q,*p) for q,p in enumerate(np.asarray(r.profile))]
    out=np.array(out); print(scene,over,'end err %.3f max %.3f match ms p50 %.2f p95 %.2f'%(E[-1],max(E),np.median(ms),np.percentile(ms,95)))
    if len(out):
        for q in range(3):
            m=out[out[:,0]==q][:,1:]
            if len(m): print('  dir',q,'n',len(m),'min rise p1/5/50/95/99',np.percentile(m[:,:2].min(1),[1,5,50,95,99]),'min spread',np.percentile(m[:,2:4].min(1),[1,5,50,95,99]),'accepted',round(m[:,8].mean(),2),'shift p5/50/95',np.percentile(m[m[:,7]>0,4],[5,50,95]) if (m[:,7]>0).any() else '-','sigma',np.median(m[m[:,7]>0,5]) if (m[:,7]>0).any() else '-')
