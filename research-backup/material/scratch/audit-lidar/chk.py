import numpy as np, sys
from scipy.spatial.transform import Rotation
np.set_printoptions(precision=3,suppress=True,linewidth=150)
T=np.load(sys.argv[1]); G=np.load(sys.argv[2]); t0=float(sys.argv[3])
R=T['Rf']; up=R[0].T@np.array([0,0,1.]); yaw=np.unwrap(np.arctan2(R[:,1,0],R[:,0,0])); print('yaw range deg',np.degrees(yaw.min()),np.degrees(yaw.max()),'total variation deg',np.degrees(np.abs(np.diff(yaw)).sum()))
print('yaw each 20s',np.degrees(yaw[::200]).round(0))
w=np.array([Rotation.from_matrix(R[i].T@R[i+1]).as_rotvec() for i in range(len(R)-1)])/0.0999
print('scan-to-scan angular rate |w| p50/p95/max rad/s',np.percentile(np.linalg.norm(w,axis=1),[50,95,100]))
sp=np.linalg.norm(T['vf'],axis=1); print('speed p50/p95/max',np.percentile(sp,[50,95,100]))
d=G['dlio_p']; q=Rotation.from_quat(G['dlio_q']).as_matrix(); y2=np.unwrap(np.arctan2(q[:,1,0],q[:,0,0])); print('dlio yaw range',np.degrees(y2.min()),np.degrees(y2.max()))
print('prism path xy', G['prism'][::200])
# relation of dlio frame to livox frame positions: fit lever between the two trajectories
