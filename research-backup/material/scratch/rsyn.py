import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np, inspect
from realtime.benchmarks import degeneracy as D
from realtime.config import g1
for scene in sys.argv[1].split(','):
    run=D.walk(D.corridor(scene),30,seed=0); cfg=D.apply_overrides(g1.core_config().lio,['x_mode=5'])
    rows=[]; src=inspect.getsource(D.evaluate).replace('        lost += not r.ok','        lost += not r.ok\n        LOG(r)')
    ns={**D.__dict__,'LOG':lambda r: rows.append((r.information_ratio,r.kept_information,r.weak_directions,r.ignored_directions,r.levelled))}; exec(src,ns); ns['evaluate'](run,cfg,True,0)
    R=np.array(rows,float); R=R[R[:,4]>0]; print(scene,'ratio p1 p50 p99 max',np.percentile(R[:,0],[1,50,99,100]).round(2),'kept p50 p90 p99',np.percentile(R[:,1],[50,90,99]).round(3))
