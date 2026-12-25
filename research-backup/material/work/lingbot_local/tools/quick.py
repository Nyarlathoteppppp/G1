import sys, numpy as np, time
from realtime.sensors.grandtour import GrandTourMission
m=GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
for n in ("hdr_front","alphasense_front_center"):
    try:
        c=m.camera(n); print(n,c.width,c.height,c.model,c.K.ravel()[[0,4,2,5]],c.D, "\n",np.round(c.T_imu_cam,3)); s=m.image_stamps(n); print(len(s), np.diff(s).mean())
    except Exception as e: print(n,repr(e))
t,p,q=m.dlio(); print(len(t),t[0],t[-1],np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
print(np.round(m.T_imu("base"),3) if "base" in m.tf else list(m.tf))
