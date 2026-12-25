import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime import _core
from realtime.benchmarks import degeneracy as D
from realtime.config import g1
from realtime.geometry import inv, yaw_of
from realtime.benchmarks.degeneracy import *
np.set_printoptions(precision=3,suppress=True,linewidth=200)
scene,sec,seed,legs=sys.argv[1],float(sys.argv[2]),int(sys.argv[3]),sys.argv[4]=='1'
run=D.walk(D.corridor(scene),sec,seed=seed)
cfg=apply_overrides(g1.core_config().lio,sys.argv[5].split(',')); 
# same loop as evaluate(), with the accepted profiles printed
import inspect
src=inspect.getsource(D.evaluate).replace('        lost += not r.ok','        lost += not r.ok\n        LOG(scan,r,T)')
A=[None]; n=[0,0]; rows=[]
def LOG(scan,r,T):
    if not r.ok: return
    E=np.asarray(r.T_world_imu)
    if r.just_levelled or A[0] is None: A[0]=T@inv(E)
    d=inv(T)@A[0]@E
    for q in r.profile:
        n[0]+=1
        if q[8]: n[1]+=1; rows.append((scan.t_end,*q[:7],q[9],*(T[:3,:3]@d[:3,3])[:3],np.degrees(yaw_of(T[:3,:3]@d[:3,:3]@T[:3,:3].T))))
ns={**D.__dict__,'LOG':LOG}; exec(src,ns)
print(ns['evaluate'](run,cfg,legs,seed)); print('tested',n[0],'used',n[1]); print('t rise- rise+ spread- spread+ e sigma curv priorsig | err x y z yaw')
for r in rows[:40]: print(np.array(r))
