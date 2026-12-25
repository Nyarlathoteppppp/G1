"""Failure behaviour of CameraTracker on the synthetic room."""
import sys, numpy as np
sys.path.insert(0,'/home/user/G1')
from realtime.tests.test_calibration import *
room=Room(); traj=Trajectory()
cfg=OnlineConfig(target_sigma=(0.0035,)*3+(0.03,)*3+(0.006,0.01))
def run(name, alter, T=45, cloudf=None):
    tr=CameraTracker(PairCalibrator(CAMERA,traj,CONFIG),TRUE,cfg,TrackerConfig(level_updates=4,monitor_groups=6))
    rng=np.random.default_rng(1); out=[]
    for t in np.arange(0,T,0.5):
        im,cal,cl=alter(t,rng)
        try: s=tr.offer(im,float(t),cl)
        except Exception as e: print(name,'EXC',t,repr(e)); break
        e=s.calibration.minus(cal); out.append((t,s.health.value,tr.level,round(float(np.degrees(np.linalg.norm(e[:3]))),2),round(1e3*e[6],1)))
    print(name,'changes',tr.changes,'rej',tr.filter.rejected)
    for o in out[::6]: print('   ',o)
def img(t,c): return room.render(CAMERA,traj.pose(t+c.time_offset)@c.T_imu_cam)
def knock(deg,ms=0):
    m=TRUE.plus(np.r_[np.radians([deg,0,0]),np.zeros(3),ms*1e-3,0])
    return lambda t,r:(img(t,TRUE if t<18 else m),TRUE if t<18 else m,room.cloud(r))
w=sys.argv[1]
if w=='a':
    run('knock6',knock(6)); run('knock12',knock(12))
    run('clock+80ms',knock(0,80))
if w=='b':
    run('covered',lambda t,r:(img(t,TRUE) if t<18 else np.full((240,320),12,np.uint8),TRUE,room.cloud(r)),T=40)
    run('noise',lambda t,r:(np.clip(img(t,TRUE)+(r.normal(0,60,(240,320)) if t>=18 else 0),0,255).astype(np.uint8),TRUE,room.cloud(r)),T=40)
    run('emptycloud',lambda t,r:(img(t,TRUE),TRUE,room.cloud(r) if t<18 else np.zeros((0,3),np.float32)),T=40)
    run('nancloud',lambda t,r:(img(t,TRUE),TRUE,room.cloud(r) if t<10 else np.where(r.random((30000,1))<.1,np.nan,room.cloud(r))),T=20)
