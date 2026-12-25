# gtd2.py ROOT mission "k=v ..." out.npy : state of every scan, for a comparison of runs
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
    T=np.asarray(r.T_world_imu); P=np.asarray(lio.covariance)
    rows.append([i,r.t,r.ok,r.rejected,r.weak_directions,r.ignored_directions,r.matched,r.points_match,r.normalized_rms,r.position_sigma,*T[:3,3],*np.asarray(r.velocity),getattr(r,'profiles',0),getattr(r,'profiles_used',0),r.kept_information,r.information_ratio,np.sqrt(np.trace(P[:3,:3])),np.sqrt(np.trace(P[6:9,6:9])),np.sqrt(np.trace(P[9:12,9:12])),*np.asarray(r.gyro_bias),*np.asarray(r.accel_bias)])
np.save(sys.argv[4],np.array(rows,float))
