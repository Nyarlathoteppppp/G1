import sys; sys.path.insert(0,'/home/user/G1')
from pathlib import Path
from realtime.benchmarks.calibration_grandtour import *
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23')
for name,n in (('hdr_front',1050),('alphasense_front_center',1060)):
    s=m.image_stamps(name); print(name,len(s),'rate',(len(s)-1)/(s[-1]-s[0]),'first rel imu',s[0]-m.imu()[0,0],'frame n rel',s[n]-m.imu()[0,0],flush=True)
    load_images(m,name,0.5,n,Path('/home/user/work/calibration/cache'))
print('done')
