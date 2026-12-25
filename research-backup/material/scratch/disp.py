# usage: disp.py scene seconds seed "k=v,..." [every]: what the witness does in a synthetic scene, with legs
import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np, inspect
from realtime.benchmarks import degeneracy as D
from realtime.config import g1
np.set_printoptions(precision=3,suppress=True,linewidth=200)
scene,sec,seed=sys.argv[1],float(sys.argv[2]),int(sys.argv[3]); every=int(sys.argv[5]) if len(sys.argv)>5 else 10
run=D.walk(D.corridor(scene),sec,seed=seed)
cfg=D.apply_overrides(g1.core_config().lio,[x for x in sys.argv[4].split(',') if x])
src=inspect.getsource(D.evaluate).replace('        lost += not r.ok','        lost += not r.ok\n        LOG(scan,r,T,lio)')
A=[None]; n=[0]; rows=[]
def LOG(scan,r,T,lio):
    if not r.ok: return
    E=np.asarray(r.T_world_imu)
    if r.just_levelled or A[0] is None: A[0]=T@np.linalg.inv(E)
    d=np.linalg.inv(T)@A[0]@E; n[0]+=1
    rows.append((scan.t_end,*(T[:3,:3]@d[:3,3])[:2],*np.asarray(r.velocity)[:2],*np.asarray(r.dispute)[:2],r.disputed,r.conflict,r.ignored_directions,len(r.profile),r.position_sigma,r.matched,r.ms_match))
ns={**D.__dict__,'LOG':LOG}; exec(src,ns)
print(scene,seed,ns['evaluate'](run,cfg,True,seed)); R=np.array(rows)
print('disputed scans',int(R[:,7].sum()),'conflict',int(R[:,8].sum()),'max dispute while undisputed',np.linalg.norm(R[R[:,7]==0,5:7],axis=1).max().round(3))
print('t err_x err_y | v | dispute | disputed conflict | ignored profiles sigma matched ms')
for r in R[::every]: print(f"{r[0]:5.1f} {r[1]:+.3f} {r[2]:+.3f} | {r[3]:+.2f} {r[4]:+.2f} | {r[5]:+.2f} {r[6]:+.2f} | {int(r[7])} {int(r[8])} | {int(r[9])} {int(r[10])} {r[11]:.3f} {int(r[12])} {r[13]:.1f}")
