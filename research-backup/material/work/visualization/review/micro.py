import time,sys
import numpy as np
from realtime.runtime.core import RealtimeCore
import realtime.visualization.live as live
T=time.thread_time
from realtime.visualization.demo import grandtour_core
from realtime.sensors.grandtour import GrandTourMission
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23'); c=grandtour_core(m); imu=m.imu(); k=0; ver=0; ch=[]
for s in m.scans(0,250):
    j=int(np.searchsorted(imu[:,0],s.t_end+.006)); c.on_imu(imu[k:j]); k=j; c.on_scan(s); ch.append(len(c.color.changed_blocks(ver))); ver=c.color.version
print("changed blocks per scan",np.percentile(ch[50:],[50,95]),"blocks",c.color.blocks,"voxels",len(c.color))
K=c.color.changed_blocks(0).tolist()
for mh in (1,2,1000):
    t=T(); n=[len(c.color.extract_block(q,mh)["views"]) for q in K]; print("min_hits",mh,"us/block %.1f"%((T()-t)/len(K)*1e6),"empty share",np.mean(np.array(n)==0),"points",sum(n))
t=T(); e=c.color.extract(min_hits=2); print("extract all %.1f ms"%((T()-t)*1e3),len(e["views"]))
last=c.color.version-1
t=T(); e=c.color.extract(since=last,min_hits=2); print("extract last scan %.2f ms"%((T()-t)*1e3),len(e["views"]))
t=time.perf_counter(); tt=[]; 
for q in K[:3000]: a=time.perf_counter(); tt.append(a)
print("perf_counter call us",(time.perf_counter()-t)/3000*1e6)
