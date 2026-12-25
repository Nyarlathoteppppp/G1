"""Real data: what do pair residuals look like at gross calibration errors? rms and correlation per pair, level 1."""
import sys; sys.path.insert(0,'/home/user/G1')
from pathlib import Path
from realtime.benchmarks.calibration_grandtour import *
import pickle
cam=sys.argv[1]
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23')
data,im=load(m,65),load_images(m,cam,0.5,1500,Path('/home/user/work/calibration/cache'))
ref=CameraCalibration.of(im.cam)
for name,d in (('0',np.zeros(8)),('1',injection(1)),('2',injection(2)),('4',injection(4)),('8',injection(8)),('16',injection(16)),('80ms',injection(ms=80)),('30cm',injection(cm=30))):
    pc=keyframes(data,im,40,60,0.5); c=ref.plus(d); pc.link(c); 
    R,C=[],[]
    for i,k in enumerate(pc.keyframes):
        for j in k.partners:
            e=pc.residuals(i,j,c,1,False)
            if e is None: continue
            r=e[0]-np.median(e[0]); R.append(1.4826*np.median(np.abs(r)))
    print(cam,name,'pairs',len(R),'rms p10/50/90',np.round(np.percentile(R,[10,50,90]),4),flush=True)
