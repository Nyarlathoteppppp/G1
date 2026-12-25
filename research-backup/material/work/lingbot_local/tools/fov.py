import numpy as np, math
from realtime.config import g1
from realtime.vision import lingbot_local as L
c=L.LingBotLocalConfig(); K=L.view_intrinsics(c)
for name,cam in (("factory 640x480 69deg",g1.factory_camera()),("forward 640x480 87deg",g1.forward_camera()),("forward 110deg pitch15",g1.forward_camera(hfov_deg=110)),("forward 87 pitch0",g1.forward_camera(pitch_deg=0))):
    R=(g1.T_BODY_IMU@cam.T_imu_cam)[:3,:3]
    for keep in (False,True):
        Rv=L.view_rotation(R,keep); _,v=L.virtual_view(np.full((480,640,3),255,np.uint8),cam,R.T@Rv@L.R_FLU_OPTICAL,K,(640,480)); print(name,"pitched" if keep else "level",round(v,3))
