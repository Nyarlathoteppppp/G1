"""Pixel / metric error conversion for direct LiDAR-to-image colouring (pinhole, 640x480 colour stream). All inputs stated."""
import numpy as np
f=615.0
print('rotation error 0.1deg ->',round(f*np.deg2rad(0.1),2),'px at any range; 0.3deg ->',round(f*np.deg2rad(0.3),2))
for z in (1,2,3,5,10): print('range',z,'m: 1 cm translation ->',round(f*0.01/z,2),'px ; MID-360 0.15deg 1-sigma bearing ->',round(z*np.deg2rad(0.15)*1e3,1),'mm =',round(f*np.deg2rad(0.15),2),'px ; 5 cm voxel ->',round(f*0.05/z,1),'px')
for w in (0.4,0.76,1.4,1.93,2.76): print('|w|',w,'rad/s: 1 ms ->',round(f*w*1e-3,2),'px; 8.7 ms ->',round(f*w*8.7e-3,1),'px; exposure 5 ms blur ->',round(f*w*5e-3,1),'px; 16.5 ms readout skew ->',round(f*w*16.5e-3,1),'px')
# point density: how many MID-360 returns per second fall in image, and voxel fill
pts=200000*0.786  # valid share measured in P13 (21.4% empty)
for n,s in dict(stock_640x480=.090,stock_1280x720=.117,chest_640x480=.100).items(): print(n,'valid points in image per second ~',int(pts*s))
