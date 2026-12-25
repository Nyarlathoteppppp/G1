import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np, json
from realtime import _core
from realtime.benchmarks.degeneracy import corridor
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.config import g1
from realtime.simulation.synthetic import walk
from realtime.localization.leg_odometry import LegConfig
from realtime.geometry import inv
scene=sys.argv[1]; over=[x for x in sys.argv[2].split(',') if x]; sec=float(sys.argv[3]) if len(sys.argv)>3 else 20
run=walk(corridor(scene),sec,seed=0)
cfg=apply_overrides(g1.core_config().lio,over+['degeneracy_sigma=0.0'])  # keep everything, so rows hold all points
cfg.degeneracy_sigma=0.0
lio=_core.Lio(cfg); k=0; rng=np.random.default_rng(0); S=[]; R=[]
for i,(scan,T) in enumerate(zip(run.scans,run.truth)):
    j=np.searchsorted(run.imu[:,0],scan.t_end+.006); lio.add_imu_batch(run.imu[k:j]); k=j
    a=min(len(run.velocity)-1,np.searchsorted(run.velocity[:,0],scan.t_end)); v=run.velocity[max(0,a-10):a+1,1:].mean(0)*1.03+rng.normal(0,.05,3)
    lio.add_velocity(scan.t_end,v,LegConfig().sigma+LegConfig().sigma_scale*float(np.linalg.norm(v)))
    r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time)
    if i>60 and r.ok:
        rows=np.asarray(lio.last_significant()); R.append((r.information_ratio,r.kept_information,r.weak_directions,len(rows)))
        if len(rows): S.append(rows)
R=np.array(R,float); print(scene,over,'info ratio p5/50/95',np.percentile(R[:,0],[5,50,95]).round(2),'weak dirs',R[:,2].mean(),'rows',R[:,3].mean())
if S:
    A=np.concatenate(S); n=len(S)
    for lo,hi in ((0,1),(1,2),(2,3),(3,4),(4,5),(5,6),(6,8),(8,12),(12,1e9)):
        m=(A[:,7]>=lo)&(A[:,7]<hi); L=A[m]
        print(f'  signif {lo:>2}-{hi:<6g} points/scan {m.sum()/n:8.1f} info/scan {A[m,8].sum()/n:9.3f}', 'levels',[int((L[:,6]==l).sum()/n) for l in range(3)],'|nx|>0.7',round(float((np.abs(L[:,3])>.7).mean()) if len(L) else 0,2))
