import sys,numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/corecopy')
from realtime.sensors.grandtour import GrandTourMission
for m in ('2024-11-11-16-14-23','2024-10-01-11-47-44','2024-11-02-21-12-51','2024-12-09-09-41-46','2024-11-18-17-13-09'):
    T=GrandTourMission('/tmp/claude-0/s/952302915169/scratchpad/novelty-search/missions/'+m).T_imu_lidar; print(m,'t (mm)',(1e3*T[:3,3]).round(1),'rot angle deg',np.degrees(np.arccos(np.clip((np.trace(T[:3,:3])-1)/2,-1,1))).round(3))
