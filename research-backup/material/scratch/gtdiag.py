# usage: gtdiag.py ROOT mission "k=v ..." : per scan ignored directions, position step and correction, compared with a reference run saved by the caller
import sys; root=sys.argv[1]; sys.path.insert(0,root)
import numpy as np
from realtime import _core
from realtime.benchmarks.lio_grandtour import make_config
from realtime.sensors.grandtour import GrandTourMission
m=GrandTourMission('/home/user/data/grandtour/'+sys.argv[2]); cfg=make_config(m,sys.argv[3].split())
lio=_core.Lio(cfg); imu=m.imu(); k=0; rows=[]
for i,scan in enumerate(m.scans(0,None)):
    j=np.searchsorted(imu[:,0],scan.t_end+cfg.lidar_time_offset+0.006); lio.add_imu_batch(imu[k:j]); k=j
    r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time)
    T=np.asarray(r.T_world_imu); pr=getattr(r,'profile',[])
    rows.append([i,r.ok,r.rejected,r.ignored_directions,r.matched,r.normalized_rms,r.position_sigma,*T[:3,3],*np.asarray(r.velocity),len(pr),sum(q[8] for q in pr)])
np.save(sys.argv[4],np.array(rows,float))
