import sys; sys.path.insert(0,'/home/user/G1')
from realtime.tests.test_calibration import *
from dataclasses import replace
# true rolling-shutter projection by fixed point vs pairs._project, and readout derivative
traj=Trajectory(); ro=0.03; c=CameraCalibration(TRUE.T_imu_cam,TRUE.time_offset,ro); pc=PairCalibrator(CAMERA,traj)
rng=np.random.default_rng(0); P=np.c_[rng.uniform(-1,1,40),rng.uniform(-.8,.8,40),rng.uniform(1.5,4,40)]
for t in (3.0,7.3):
    T=traj.pose(t+c.time_offset)@c.T_imu_cam; X=P@T[:3,:3].T+T[:3,3]
    def true(ro):
        v=np.full(40,119.5)
        for _ in range(30):
            uv=np.array([core_camera(CAMERA).project(((x-(Q:=traj.pose(t+c.time_offset+(vv/240-.5)*ro)@c.T_imu_cam)[:3,3])@Q[:3,:3]).astype(np.float32)[None])[0] for x,vv in zip(X,v)]); v=np.nan_to_num(uv[:,1],nan=119.5)
        return uv
    view=pc._view(type('K',(),{'t':t})(),c); p,dp,uv,ph=pc._project(view,c,X.astype(np.float32)); u=true(ro); g=true(0)
    m=np.isfinite(uv).all(1)&np.isfinite(u).all(1)&np.isfinite(g).all(1); print('rs err px',np.abs(uv-u)[m].max(),'rs effect',np.abs(u-g)[m].max(), m.sum())
    for ax in (0,1):
        gg=np.zeros((40,2)); gg[:,ax]=1; J=pc._chain(pc._surface_gradient(p,gg[:,0],gg[:,1]),p,dp,ph)[:,7]; num=((true(ro+2e-3)-true(ro-2e-3))/4e-3)[:,ax]; print('  J err',np.nanmax(np.abs(J-num)[m]),'scale',np.nanmax(np.abs(num[m])))
