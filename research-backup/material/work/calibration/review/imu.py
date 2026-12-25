"""Fine calibration with the IMU stamps corrected by 8.7 ms, for comparison with the 'repeat' rows (same windows, start 0)."""
import sys; sys.path.insert(0,'/home/user/G1')
from pathlib import Path
from realtime.benchmarks.calibration_grandtour import *
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23')
raw=m.imu(); base=raw[0,0]
W=Path('/home/user/work/calibration')
for delay in (0.0087,0.0):
    x=raw.copy(); x[:,0]-=delay; m.imu=lambda x=x:x
    data=load(m,102); data.base=base
    for cam in ('hdr_front','alphasense_front_center'):
        im=load_images(m,cam,0.5,1500,W/'cache')
        for s in (20,40,60,80):
            r=batch(data,im,s,s+20,np.zeros(8),0.5); print(delay,cam,s,r['error'][:7],'res',r['residual'],'sig_t',round(r['sigma'][6],2),flush=True)
