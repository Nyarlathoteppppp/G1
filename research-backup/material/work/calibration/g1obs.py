import sys; sys.path.insert(0,'/home/user/G1')
from realtime.tests.test_calibration import *
from realtime.config.g1 import factory_camera, forward_camera, T_BODY_IMU
from realtime.calibration.state import DISPLAY_UNITS
np.set_printoptions(precision=2,suppress=True,linewidth=180)
class Walk(Trajectory):
    def __init__(s,kind): s.kind=kind
    def pose(s,t):
        k=s.kind; f=2*np.pi*1.25; yaw=0.0; x=.35*np.sin(.35*t)*3-0.6; pitch=.01*np.sin(2*f*t)
        if k!='straight': yaw=.9*np.sin(.5*t)
        if k=='bow': pitch+=.17*np.sin(.8*t)
        B=make(Rotation.from_euler('ZYX',[yaw,pitch,.058*np.sin(f*t)]).as_matrix(),[x,.045*np.sin(f*t),.76])
        return B@T_BODY_IMU
room=Room()
for name,c in (('factory',factory_camera(320,240)),('forward',forward_camera(320,240))):
    for kind in ('straight','yaw','bow'):
        tr=Walk(kind); true=CameraCalibration(c.T_imu_cam,0.0); c0=replace(c,readout_time=0.0); rng=np.random.default_rng(1)
        pc=PairCalibrator(c0,tr,PairConfig(points=600,bin_px=12,max_partners=4))
        for t in np.arange(0,14,.45):
            im=room.render(c0,tr.pose(t)@c.T_imu_cam).astype(float)*rng.uniform(.7,1.1)+rng.normal(0,1.5,(240,320)); pc.add(np.clip(im,0,255).astype(np.uint8),t,room.cloud(rng))
        d=np.r_[np.radians([.6,-.6,.6]),.015,-.015,.015,.01,0]
        try:
            r=refine(pc,true.plus(d)); print(name,kind,'err',r.calibration.minus(true)*DISPLAY_UNITS,'sig',r.sigma*DISPLAY_UNITS,'pairs',r.pairs,'unobs',r.unobservable.round(2).tolist(),flush=True)
        except Exception as e: print(name,kind,repr(e),flush=True)
