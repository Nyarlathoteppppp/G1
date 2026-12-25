"""H5 real check: examples/office.npz (static single-station scan, 30.47 s, real). Height bands relative to a locally fitted floor."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/src']
import numpy as np
from edge_plan import grid_from_points
from planner import clearance
P=np.load('/home/user/G1/examples/office.npz',allow_pickle=False)['lidar_xyz_mm'].astype('f8')/1000; print('points',len(P),'z range',P[:,2].min(),P[:,2].max())
# robust global plane near z=0
k=np.abs(P[:,2])<.10; A=np.c_[P[k][:,:2],np.ones(k.sum())]; c=np.linalg.lstsq(A,P[k][:,2],rcond=None)[0]
for _ in range(10): r=P[k][:,2]-A@c; w=np.abs(r)<.03; c=np.linalg.lstsq(A[w],P[k][w,2],rcond=None)[0]
z=P[:,2]-np.c_[P[:,:2],np.ones(len(P))]@c; print('fitted floor plane',np.round(c,4)); rr=np.linalg.norm(P[:,:2],axis=1)
print('band share of all floor-near points (|z|<=0.10):')
for lo,hi in ((-.10,-.06),(-.06,-.03),(-.03,.03),(.03,.06),(.06,.10)): q=(z>lo)&(z<=hi); print(f'  ({lo:+.2f},{hi:+.2f}] m: {q.sum():7d}  {100*q.sum()/((z>-.1)&(z<=.1)).sum():.2f}%')
# cells that are floor but blocked, by what is in them
xy=np.floor(P[:,:2]/.05).astype(int); key=(xy[:,0]+4000)*8000+xy[:,1]+4000; u,inv=np.unique(key,return_inverse=True); n=lambda m: np.bincount(inv[m],minlength=len(u))
fl=n(np.abs(z)<=.03)>=3; low=n((z>.03)&(z<=.06)); mid=n((z>.06)&(z<=.15)); hi=n((z>.15)&(z<=1.9)); occ=(low+mid+hi)>0; R=np.hypot(((u//8000)-4000+.5)*.05,((u%8000)-4000+.5)*.05)
for a,b in ((.9,2),(2,3),(3,4),(4,6),(6,9)):
    m=(R>=a)&(R<b)&fl; bl=m&occ; ol=bl&(mid==0)&(hi==0); print(f'  r {a}-{b} m: floor cells {m.sum()}, blocked {100*bl.sum()/max(m.sum(),1):.1f}%, blocked ONLY by 3-6 cm points {100*ol.sum()/max(m.sum(),1):.1f}%  (of blocked: {100*ol.sum()/max(bl.sum(),1):.0f}%), with exactly 1 such point {100*(ol&(low==1)).sum()/max(m.sum(),1):.1f}%')
s=np.abs(z)<.03; print('floor residual std within 3 m',z[s&(rr<3)].std(),' 3-6 m',z[s&(rr>3)&(rr<6)].std())
