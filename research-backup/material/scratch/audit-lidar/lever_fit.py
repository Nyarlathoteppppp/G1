"""Estimate IMU position in point-cloud frame from data: D2[t] - IMU double integral = -D2[R] l  (+ accel bias term). usage: data st delay traj.npz key"""
import sys, pathlib; sys.path.insert(0,str(pathlib.Path(__file__).parent))
from harness import *
from scipy.spatial.transform import Rotation
np.set_printoptions(precision=4,suppress=True,linewidth=150)
a=Flight(sys.argv[1],float(sys.argv[2]),float(sys.argv[3])); T=np.load(sys.argv[4]); k=sys.argv[5]
R,t=T['R'+k],T['t'+k]; n=len(t); G=np.array([0,0,9.80665])
rows=[];ys=[]
for s in (1,2,3):
  rows=[];ys=[]
  for i in range(40,n-2*s-1):
    j,l=i+s,i+2*s
    # position triple: p_l - p_j - (p_j - p_i)*(dt2/dt1); use map rotation at j as reference
    _,_,dp2=a.preintegrate(j,l,R[j]); _,_,dp1=a.preintegrate(j,i,R[j])   # both start with same v at j
    dt2=a.centers[l]-a.centers[j]; dt1=a.centers[j]-a.centers[i]
    # p_l=p_j+v dt2+dp2 ; p_i=p_j - v dt1 + dp1  -> eliminate v
    pred=dp2/dt2+dp1/dt1; meas=(t[l]-t[j])/dt2+(t[i]-t[j])/dt1
    A=-((R[l]-R[j])/dt2+(R[i]-R[j])/dt1)       # effect of lever l: imu pos = t + R l
    B=R[j]*0.5*(dt2+dt1)                        # accel bias in body (measured acc = true + b)
    rows.append(np.hstack([A,B])); ys.append(meas-pred)   # lidar motion = imu motion - R l terms - bias
  M=np.concatenate(rows); y=np.concatenate(ys)
  M2=M.copy(); M2[:,3:]*=-1
  w=np.ones(len(y))
  for it in range(10):
    x=np.linalg.lstsq(M2*w[:,None],y*w,rcond=None)[0]; e=y-M2@x; sc=1.4826*np.median(np.abs(e)); w=1/np.sqrt(1+(e/(2*sc))**2)
  cov=np.linalg.inv((M2*w[:,None]).T@(M2*w[:,None]))*sc**2
  print(f'baseline {s} scans: IMU in cloud frame (m) =',x[:3],'+-',np.sqrt(np.diag(cov))[:3],' residual acc bias (m/s2)',x[3:],' resid std before/after',1.4826*np.median(np.abs(y)),sc)
