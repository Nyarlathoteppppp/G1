"""Real G1 gyro (HR2-KILO), simulated image rotation rates: does the coarse time offset survive a periodic gait?"""
import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from scipy.spatial.transform import Rotation
from realtime.calibration.coarse import *
from realtime.sensors.bag import BagReplay
from realtime.geometry import make
import os
Rtrue=Rotation.from_euler('xyz',[100,5,-80],degrees=True).as_matrix()
for bag in ('spin','run'):
    f=f'/home/user/work/calibration/review/{bag}.npy'
    if not os.path.exists(f):
        rows=[e.data for e in BagReplay(f'/home/user/data/hr2kilo/{bag}.bag').events(('imu',))]; np.save(f,np.array(rows))
    imu=np.load(f); t=imu[:,0]; w=imu[:,1:4]; print(bag,'dur',round(t[-1]-t[0],1),'rate',round(len(t)/(t[-1]-t[0])),'std',w.std(0).round(2))
    g=GyroIntegral(t,w); rng=np.random.default_rng(0)
    for off in (0.0,0.08,0.3,0.7,1.3):
        res=[]
        for s in np.arange(t[0]+5,t[-1]-32,15):
            for hz in (10,30):
              t0=np.arange(s,s+30,1/hz); 
              v=g.mean(t0+off,t0+1/hz+off)@Rtrue+rng.normal(0,0.05,(len(t0),3))
              vr=VisualRotations(t0,t0+1/hz,v,np.full(len(t0),100))
              r=coarse_calibration(vr,g)
              c=0
              
              side=r.lead #cc[np.abs(grid-lo)>0.12].max() if (np.abs(grid-lo)>0.12).any() else 0
              res.append((round(1e3*(r.time_offset-off),1),round(np.degrees(Rotation.from_matrix(Rtrue.T@r.R_imu_cam).magnitude()),2),r.ok,round(r.correlation,2),round(c,2),round(side,2),round(r.axis_ratio,2)))
        res=np.array(res,object); print(' off',off,'n',len(res)); print('   ',[tuple(x) for x in res[:2]], 'worst dt',np.abs(res[:,0].astype(float)).max(),'ok-but-wrong',sum(bool(a[2]) and (abs(a[0])>10 or a[1]>3) for a in res),'min lead',min(res[:,5]),'not ok',sum(not a[2] for a in res),'min peak',min(res[:,4]))
