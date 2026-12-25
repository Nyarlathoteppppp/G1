import numpy as np
O='/tmp/claude-0/s/952302915169/scratchpad/'
d=np.load(O+'legs_lc_a.npz'); t,vl,v=d['t'],d['vl'],d['v']; T=np.load(O+'lc_a.npz')['T'][-len(t):]
g=np.array([[-1,0,0],[0,1,0],[0,0,-1.]])
import sys; sys.path.insert(0,'/home/user/work/lio_dev')
from realtime.config import g1
B=np.asarray(g1.core_config().lio.T_body_imu)[:3,:3]   # imu -> body
Rwb=np.einsum('nij,kj->nik',T[:,:3,:3],B)     # world_body = world_imu * (body_imu)^T
vb=np.einsum('nji,nj->ni',Rwb,v); vlb=np.einsum('nji,nj->ni',Rwb,vl)
yaw=np.unwrap(np.arctan2(Rwb[:,1,0],Rwb[:,0,0])); wz=np.gradient(yaw,t)
w=50; rows=[]
for a in range(60,len(t)-w,w):
    s=slice(a,a+w); m=vb[s].mean(0); l=vlb[s].mean(0); rows.append((t[a]-t[0],*m,*l,wz[s].mean(),np.abs(wz[s]).mean(),np.degrees(np.arcsin(-Rwb[s,2,0])).mean(),np.degrees(np.arctan2(Rwb[s,2,1],Rwb[s,2,2])).mean()))
r=np.array(rows); np.set_printoptions(precision=3,suppress=True,linewidth=170)
sp=np.linalg.norm(r[:,1:3],axis=1)
k=sp>0.25
print('5 s windows',k.sum(),'body direction of motion [deg] p5 50 95',np.percentile(np.degrees(np.arctan2(r[k,2],r[k,1])),[5,50,95]))
A=r[k]; print('regression of leg velocity on scan velocity (body x,y):'); 
X=np.column_stack([A[:,1],A[:,2],np.ones(len(A))]); print('x',np.linalg.lstsq(X,A[:,4],rcond=None)[0],'y',np.linalg.lstsq(X,A[:,5],rcond=None)[0])
res=A[:,4]-X@np.linalg.lstsq(X,A[:,4],rcond=None)[0]; print('residual std x',res.std())
q=(A[:,4]-A[:,1]); print('corr of (leg-scan) x with speed',np.corrcoef(q,A[:,1])[0,1],'wz',np.corrcoef(q,A[:,7])[0,1],'|wz|',np.corrcoef(q,A[:,8])[0,1],'pitch',np.corrcoef(q,A[:,9])[0,1],'time',np.corrcoef(q,A[:,0])[0,1])
h=np.degrees(np.arctan2(v[:,1],v[:,0]))
H=np.array([np.degrees(np.arctan2(*np.mean(v[a:a+w,:2],0)[::-1])) for a in range(60,len(t)-w,w)])[k]
for lo in range(-180,180,45):
    m=(H>=lo)&(H<lo+45); 
    if m.sum()>2: print('heading',lo,'n',m.sum(),'scale x',np.median(A[m,4]/A[m,1]).round(3),'dy',np.median(A[m,5]-A[m,2]).round(3),'speed',np.median(A[m,1]).round(2))
print(np.c_[A[:,0],A[:,1:3],A[:,4:6],A[:,7],A[:,9]][::6])
