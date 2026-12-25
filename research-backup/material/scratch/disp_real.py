# disagreement between scans and legs on real G1 walks (public HR2-KILO bags): usage disp_real.py bag stop [k=v,...]
import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime.benchmarks import blind_direction as B
from realtime.benchmarks.degeneracy import apply_overrides
from realtime.config import g1
from realtime.localization.leg_odometry import LegConfig
from realtime.sensors.bag import BagReplay
bag,stop=sys.argv[1],float(sys.argv[2]); off=0.0087
f=B.Filter(None,LegConfig(),off)
cfg=g1.core_config().lio; cfg.lidar_time_offset=off
apply_overrides(cfg,(sys.argv[3] if len(sys.argv)>3 else 'dispute_speed=10').split(','))
f.lio=B._core.Lio(cfg); rows=[]
proc=f.lio.process
class L:                      # same object, results recorded
    def __getattr__(s,k): return getattr(lio,k)
    def process(s,*a):
        r=lio.process(*a); rows.append((r.t,*np.asarray(r.dispute),np.linalg.norm(np.asarray(r.velocity)[:2]),r.disputed,r.conflict,r.ignored_directions,np.linalg.norm(np.asarray(f.gyro)-np.asarray(r.gyro_bias)),*np.asarray(r.T_world_imu)[:3,3])); return r
lio=f.lio; f.lio=L()
up=np.asarray(g1.core_config().lio.T_body_imu)[:3,:3]
pend,last,k=[],-np.inf,0
for e in BagReplay(bag,topics={"/livox/imu":"imu","/livox/lidar":"scan","/g1/joint_state":"joints"}).events(("imu","scan","joints"),0,stop):
    if e.kind=="imu": last=e.data[0]; f.imu(e.data)
    elif e.kind=="joints":
        k+=1
        if k%4==0: f.feet(e.data.t,e.data.position.reshape(2,3)@up,e.data.velocity.reshape(2,3)@up)
    else: pend.append(e.data)
    while pend and last>=pend[0].t_end+off: f.scan(pend.pop(0),np.eye(3)[0])
R=np.array(rows); R=R[50:]; h=np.linalg.norm(R[:,1:3],axis=1)
print(bag.split('/')[-1],'scans',len(R),'speed p50/p95',np.percentile(R[:,4],[50,95]).round(2),'| horizontal dispute p50/p95/p99/max',np.percentile(h,[50,95,99,100]).round(3),'| vertical p95/max',np.percentile(np.abs(R[:,3]),[95,100]).round(3),'| disputed',int(R[:,5].sum()),'conflict',int(R[:,6].sum()),'ignored',int((R[:,7]>0).sum()),'path end',R[-1,9:].round(3))
i=int(np.argmax(h)); print('  worst at',round(R[i,0]-R[0,0],1),'s: dispute',R[i,1:4].round(2),'speed',R[i,4].round(2),'turn rate',R[i,8].round(2))
for a,b in ((0,.3),(.3,.6),(.6,1),(1,2)):
    m=(R[:,4]>=a)&(R[:,4]<b)
    if m.sum()>20: print(f'  speed {a}-{b}: n {m.sum()} dispute p95 {np.percentile(h[m],95):.3f} max {h[m].max():.3f}')
if len(sys.argv)>4: np.save(sys.argv[4],R)
