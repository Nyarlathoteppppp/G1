import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime import _core
from realtime.benchmarks.degeneracy import corridor
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.config import g1
from realtime.simulation.synthetic import walk
from realtime.localization.leg_odometry import LegConfig
from realtime.geometry import inv
scene=sys.argv[1]; over=[x for x in sys.argv[2].split(',') if x]; sec=float(sys.argv[3])
run=walk(corridor(scene),sec,seed=0)
cfg=apply_overrides(g1.core_config().lio,over)
lio=_core.Lio(cfg); k=0; rng=np.random.default_rng(0); out=[]; A=None
np.set_printoptions(precision=1,suppress=True,linewidth=200)
for i,(scan,T) in enumerate(zip(run.scans,run.truth)):
    j=np.searchsorted(run.imu[:,0],scan.t_end+.006); lio.add_imu_batch(run.imu[k:j]); k=j
    a=min(len(run.velocity)-1,np.searchsorted(run.velocity[:,0],scan.t_end)); v=run.velocity[max(0,a-10):a+1,1:].mean(0)*1.03+rng.normal(0,.05,3)
    lio.add_velocity(scan.t_end,v,LegConfig().sigma+LegConfig().sigma_scale*float(np.linalg.norm(v)))
    r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time)
    if r.just_levelled: A=T@inv(np.asarray(r.T_world_imu))
    if A is None or not r.ok: continue
    e=(A@np.asarray(r.T_world_imu))[:3,3]-T[:3,3]
    P=r.profile
    if i>70:
        for q in range(len(P)): out.append((q,r.points_match,e[0],P[q,9],*(P[q,:9]-P[q,4])))
out=np.array(out)
print(scene,over,'directions',np.bincount(out[:,0].astype(int)) if len(out) else 0)
for q in range(3):
    m=out[out[:,0]==q] if len(out) else []
    if len(m)==0: continue
    print(' dir',q,'n',len(m),'points',m[:,1].mean().round(),'median cost rise at shifts',np.median(m[:,4:],0)); print('    p5',np.percentile(m[:,4:],5,axis=0)); print('    p95',np.percentile(m[:,4:],95,axis=0))
    for row in m[::max(1,len(m)//6)]: print('      err_x %.3f prior %.3f'%(row[2],row[3]),row[4:])
