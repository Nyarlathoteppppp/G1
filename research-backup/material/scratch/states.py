import sys; root=sys.argv[1]; sys.path.insert(0,root)
import numpy as np
np.set_printoptions(precision=3,suppress=True,linewidth=200)
from realtime import _core
from realtime.benchmarks.lio_grandtour import make_config
from realtime.sensors.grandtour import GrandTourMission
m=GrandTourMission('/home/user/data/grandtour/'+sys.argv[2]); cfg=make_config(m,sys.argv[3].split())
lio=_core.Lio(cfg); imu=m.imu(); k=0
for i,scan in enumerate(m.scans(0,None)):
    j=np.searchsorted(imu[:,0],scan.t_end+cfg.lidar_time_offset+0.006); lio.add_imu_batch(imu[k:j]); k=j
    r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time); P=np.asarray(lio.covariance); s=np.sqrt(np.diag(P))
    if i in (100,300) or (i>=int(sys.argv[4]) and i<int(sys.argv[5]) and i%int(sys.argv[6])==0):
        print(i,'g',np.asarray(r.gravity),'sg',s[15:18],'ba',np.asarray(r.accel_bias),'sba',s[12:15],'bg[deg/s]',np.degrees(np.asarray(r.gyro_bias)),'sbg',np.degrees(s[9:12]),'sR',np.degrees(s[:3]),'v',np.asarray(r.velocity),'sv',s[6:9],'matched',r.matched)
