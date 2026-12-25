"""H4. Real gyro/accel bias change between the two static windows (GrandTour, ANYmal-mounted MID-360, NOT G1), and what a frozen start bias would cost."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B]
from harness import *
from capture import imu_samples
import inspect
np.set_printoptions(precision=5,suppress=True)
D=f'{B}/data/gt1114'; a=Flight(D,3.5,0.0); ns,imu=imu_samples(D,{}); t=(ns-a.t0)*1e-9; g=imu[:,:3]; ac=imu[:,3:]
print('imu span',t[0],t[-1],'n',len(t),' units: |acc| mean static',np.linalg.norm(ac[(t>=0)&(t<3.5)].mean(0)))
W=[(0,3.5),(311,326)]; b=[]
for lo,hi in W: k=(t>=lo)&(t<hi); b.append(g[k].mean(0)); print(f'window {lo}-{hi} s: n {k.sum()} gyro mean {g[k].mean(0)} rad/s, std {g[k].std(0)}, s.e. {g[k].std(0)/np.sqrt(k.sum())}; acc mean {ac[k].mean(0)} |acc| {np.linalg.norm(ac[k].mean(0)):.5f}')
d=b[1]-b[0]; print('bias change over',W[1][0]-W[0][1],'s:',d,'rad/s ->',np.degrees(d),'deg/s; |d|',np.linalg.norm(d))
print('attitude error if only the start bias were used and no lidar correction: linear drift model ->',np.degrees(np.linalg.norm(d))*.5*320,'deg after 320 s; per 0.1 s scan', 1e3*np.linalg.norm(d)*.1,'mrad')
# spread of 3.5 s window means inside the long static window = how repeatable a short window is
k=(t>=311)&(t<326); gg=g[k]; m=len(gg)//4; print('sub-window means within the end static window (std across 4):',np.array([gg[i*m:(i+1)*m].mean(0) for i in range(4)]).std(0))
T=np.load(f'{B}/out/gt1114_traj_d0.npz')
from scipy.spatial.transform import Rotation
R=T['Rf']; dl=Rotation.from_matrix(np.einsum('nji,njk->nik',R[:-1],R[1:])).as_rotvec(); dt=np.diff(a.centers); wm=np.array([[np.trapezoid(np.interp(np.linspace(a.centers[i],a.centers[i+1],21),t,g[:,c]),np.linspace(a.centers[i],a.centers[i+1],21)) for c in range(3)] for i in range(len(dl))])
r=(wm-dl)/dt[:,None]; 
for lo in range(0,3270,545): s=slice(lo,min(lo+545,len(r))); print(f'  bias implied by lidar rotations, scans {lo}-{lo+545}: {np.median(r[s],0)} rad/s')
