import sys; sys.path.insert(0,'/home/user/work/calibration')
from explore import *; from realtime.calibration.coarse import *; from realtime.calibration.state import *
cam=sys.argv[1]; c,st,im=images(cam,.5); imu=M.imu(); base=imu[0,0]; gy=GyroIntegral(imu[:,0],imu[:,1:4])
for a,b in ((20,50),(50,80),(80,110),(110,140)):
    ids=np.nonzero((st>base+a)&(st<base+b))[0]; t=time.perf_counter()
    v=visual_rotations(c,st,lambda i:np.asarray(im[i]),ids); el=time.perf_counter()-t
    r=coarse_calibration(v,gy); D=c.T_imu_cam[:3,:3].T@r.R_imu_cam
    print(cam,a,b,'n',r.samples,r.inliers,'err deg',np.degrees(Ro.from_matrix(D).as_rotvec()).round(2),'dt ms %.1f'%(1e3*r.time_offset),'corr %.3f ratio %.2f res %.4f sig %.2fdeg %.1fms'%(r.correlation,r.axis_ratio,r.residual,np.degrees(r.sigma_rotation),1e3*r.sigma_time),r.ok,r.reasons,'%.0f ms/img'%(1e3*el/len(ids)),flush=True)
