import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime import _core
from realtime.benchmarks.lio_grandtour import make_config
from realtime.sensors.grandtour import GrandTourMission
m=GrandTourMission('/home/user/data/grandtour/'+sys.argv[1]); cfg=make_config(m,sys.argv[2].split()); lio=_core.Lio(cfg); imu=m.imu(); k=0; r_=[]
for scan in m.scans(0,None):
    j=np.searchsorted(imu[:,0],scan.t_end+cfg.lidar_time_offset+0.006); lio.add_imu_batch(imu[k:j]); k=j
    r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time)
    if r.ok: r_.append((r.information_ratio,r.kept_information,r.ignored_directions))
R=np.array(r_)[60:]; r=R[:,0]; print(sys.argv[1],'ratio p1 p5 p25 p50',np.percentile(r,[1,5,25,50]).round(2),'share <1.5 <2.5 <4 <8 <20',[(r<x).mean().round(3) for x in (1.5,2.5,4,8,20)],'ignored',(R[:,2]>0).mean().round(3))
