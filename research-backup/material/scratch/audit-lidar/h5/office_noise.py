import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h5']
from rnoise import *
P=np.load('/home/user/G1/examples/office.npz',allow_pickle=False)['lidar_xyz_mm'].astype('f8')/1000
k=np.abs(P[:,2])<.10; A=np.c_[P[k][:,:2],np.ones(k.sum())]; c=np.linalg.lstsq(A,P[k][:,2],rcond=None)[0]
for _ in range(10): w=np.abs(P[k][:,2]-A@c)<.03; c=np.linalg.lstsq(A[w],P[k][w,2],rcond=None)[0]
Q=np.c_[P[:,:2],P[:,2]-np.c_[P[:,:2],np.ones(len(P))]@c]; f=np.abs(Q[:,2])<.03
# sensor position: every return lies in elevation [-52,+7] deg below/above an inverted sensor -> blind disc radius h/tan(52)
hz=np.linalg.norm(Q[f][:,:2],axis=1); print('floor returns: min horizontal radius about (0,0) %.3f m, 0.1%% quantile %.3f m'%(hz.min(),np.quantile(hz,.001)))
for h in (0.433,0.8,1.0,1.235,1.3): el=np.degrees(np.arctan2(h-Q[:,2],np.linalg.norm(Q[:,:2],axis=1))); print(f'  assume sensor at (0,0,{h}): returns outside the -7..52 deg band (tolerance 1 deg): {100*((el>53)|(el<-8)).mean():.2f}%, max depression {el.max():.1f} deg, max elevation {-el.min():.1f} deg')
h=hz.min()*np.tan(np.radians(52)); print('height implied by the blind disc %.3f m'%h)
for hh in sorted({round(h,3),1.235}): est(Q,np.array([0,0,hh]),f'REAL office.npz, assumed h={hh} m',nmin=25)
