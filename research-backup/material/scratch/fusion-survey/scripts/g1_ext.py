import numpy as np
np.set_printoptions(precision=5,suppress=True)
def R(r,p,y):
    cr,sr=np.cos(r),np.sin(r);cp,sp=np.cos(p),np.sin(p);cy,sy=np.cos(y),np.sin(y)
    return np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])@np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])@np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
def T(xyz,rpy):
    M=np.eye(4);M[:3,:3]=R(*rpy);M[:3,3]=xyz;return M
inv=np.linalg.inv
T_torso_lidar=T([0.0002835,0.00003,0.428434],[np.pi,0.05112069379091391,0])
T_torso_d435=T([0.0576235,0.01753,0.42987],[0,0.8307767239493009,0])
T_link_optical=np.eye(4);T_link_optical[:3,:3]=np.array([[0,0,1],[-1,0,0],[0,-1,0]])   # optical z fwd -> link x fwd
T_depth_color=T([0,0.015,0],[0,0,0])                                                # nominal realsense-ros URDF
T_torso_coloropt=T_torso_d435@T_depth_color@T_link_optical
T_coloropt_lidar=inv(T_torso_coloropt)@T_torso_lidar
print('T_torso_lidar\n',T_torso_lidar);print('T_torso_coloropt\n',T_torso_coloropt)
print('T_coloropt_lidar (p_cam = T p_lidar)\n',T_coloropt_lidar)
print('baseline |t| m',np.linalg.norm(T_coloropt_lidar[:3,3]),' down pitch deg cam',np.degrees(0.8307767239493009),' lidar pitch deg',np.degrees(0.05112069379091391))
# Livox IMU chip expressed in lidar frame -> torso
p_imu_l=np.array([0.011,0.02329,-0.04412,1]); print('livox imu in torso',T_torso_lidar@p_imu_l)
# FOV geometry: camera at height; elevation coverage of camera vs lidar
vf=np.radians(42);hf=np.radians(69)   # D435 color nominal FOV  H69 V42
print('camera elevation span deg: centre',-47.6,' top',-47.6+21,' bottom',-47.6-21)
print('inverted lidar elevation span: -52..+7')
# lidar sample directions inside camera FOV
az=np.radians(np.arange(-180,180,0.5));el=np.radians(np.arange(-7,52.01,0.5))
A,E=np.meshgrid(az,el);d=np.stack([np.cos(E)*np.cos(A),np.cos(E)*np.sin(A),np.sin(E)],-1).reshape(-1,3);w=np.cos(E).reshape(-1)
for rng in (1.0,2.0,5.0):
    p=d*rng;pc=(T_coloropt_lidar[:3,:3]@p.T).T+T_coloropt_lidar[:3,3]
    ok=(pc[:,2]>0.1)&(np.abs(pc[:,0]/pc[:,2])<np.tan(hf/2))&(np.abs(pc[:,1]/pc[:,2])<np.tan(vf/2))
    print('range',rng,'fraction of lidar solid angle inside colour FOV %.3f'%(w[ok].sum()/w.sum()))
# visible ground strip for a standing robot
h=1.25
for e in (47.6-21,47.6,47.6+21): print('ground hit at depression',round(e,1),'deg ->',round(h/np.tan(np.radians(e)),2),'m')
