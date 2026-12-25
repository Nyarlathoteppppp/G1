# lc.py ROOT bag "k=v,.." legs(0/1) out.npz [stop]: odometry on a G1 bag, everything about each scan is saved
import sys; root=sys.argv[1]; sys.path.insert(0,root)
import numpy as np
from realtime import _core
from realtime.benchmarks import blind_direction as B
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.config import g1
from realtime.localization.leg_odometry import LegConfig
from realtime.sensors.bag import BagReplay
bag,legs=sys.argv[2],int(sys.argv[4]); stop=float(sys.argv[6]) if len(sys.argv)>6 else None; off=0.0087
f=B.Filter(None,LegConfig() if legs else None,off)
cfg=g1.core_config().lio; cfg.lidar_time_offset=off
apply_overrides(cfg,[x for x in sys.argv[3].split(',') if x])
lio=B._core.Lio(cfg); rows=[]; TT=[]
class L:
    def __getattr__(s,k): return getattr(lio,k)
    def process(s,*a):
        r=lio.process(*a); g=lambda n,d=0: getattr(r,n,d)
        TT.append(np.asarray(r.T_world_imu)); rows.append((r.t,r.ok,r.just_levelled,r.position_sigma,r.weak_directions,r.ignored_directions,g('profiles'),g('profiles_used'),g('disputed'),g('conflict'),*np.asarray(g('dispute',np.zeros(3))),r.information_ratio,r.kept_information,r.matched,r.points_match,r.ms_total,*np.asarray(r.velocity),*np.asarray(r.gyro_bias),*np.asarray(r.gravity))); return r
f.lio=L()
up=np.asarray(g1.core_config().lio.T_body_imu)[:3,:3]; pend,last,k=[],-np.inf,0
for e in BagReplay(bag,topics={"/livox/imu":"imu","/livox/lidar":"scan","/g1/joint_state":"joints"}).events(("imu","scan","joints"),0,stop):
    if e.kind=="imu": last=e.data[0]; f.imu(e.data)
    elif e.kind=="joints":
        k+=1
        if k%4==0: f.feet(e.data.t,e.data.position.reshape(2,3)@up,e.data.velocity.reshape(2,3)@up)
    else: pend.append(e.data)
    while pend and last>=pend[0].t_end+off: f.scan(pend.pop(0),np.eye(3)[0])
R=np.array(rows,float); T=np.array(TT); np.savez(sys.argv[5],R=R,T=T)
i=int(np.flatnonzero(R[:,2])[-1]) if R[:,2].any() else 0; p=T[i:,:3,3]
print(sys.argv[3],'legs',legs,'scans',len(R),'path',round(float(np.linalg.norm(np.diff(p[::5],axis=0),axis=1).sum()),1),'end-start',(p[-1]-p[0]).round(2),'extent',(p.max(0)-p.min(0)).round(1),'sigma end',R[-1,3].round(3),'ignored',(R[i:,5]>0).mean().round(3),'prof',int(R[:,6].sum()),int(R[:,7].sum()),'disputed',int(R[:,8].sum()),'conflict',int(R[:,9].sum()),'ms',np.percentile(R[:,17],[50,95]).round(2))
