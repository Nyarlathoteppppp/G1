"""H5 REAL dwell curve: GrandTour (ANYmal + MID-360) end static window, local floor fit, ORIGINAL Aggregate + grid_from_points."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/src']
from harness import *; from edge_plan import grid_from_points
np.set_printoptions(precision=1,suppress=True,linewidth=170)
a=Flight(f'{B}/data/gt1114',3.5,0.0); T=np.load(f'{B}/out/gt1114_traj_d0.npz'); R,t=T['Rf'],T['tf']; S=surfel()
for nm,i0,i1 in (('start window',2,33),('end window',3112,3262)):
    mv=np.linalg.norm(t[i0:i1]-t[i0],axis=1).max(); q=[]
    for i in range(i0,i1): f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); x,_=a.compensate(i,f[(d>.38**2)&(d<22**2)],R[i]); q.append(x@R[i].T+t[i])
    c0=t[i0]; A=np.concatenate(q); z0=c0[2]-0.868; k=(np.linalg.norm(A[:,:2]-c0[:2],axis=1)<3)&(np.abs(A[:,2]-z0)<.15); M=np.c_[A[k][:,:2]-c0[:2],np.ones(k.sum())]; y=A[k][:,2]; c=np.linalg.lstsq(M,y,rcond=None)[0]
    for _ in range(15): w=np.abs(y-M@c)<.03; c=np.linalg.lstsq(M[w],y[w],rcond=None)[0]
    res=(y-M@c)[np.abs(y-M@c)<.03]; print(f'{nm}: scans {i0}-{i1}, max motion {100*mv:.1f} cm, local floor slope {np.degrees(np.arctan(np.hypot(*c[:2]))):.2f} deg, residual std {1e3*res.std():.1f} mm')
    E=6; b=[-E*1000,-E*1000,E*1000,E*1000]; cc=(np.arange(2*E*20)+.5)*.05-E; X,Y=np.meshgrid(cc,cc); rr=np.hypot(X,Y); g=S.Aggregate(.025)
    for j,x in enumerate(q):
        L=np.c_[x[:,:2]-c0[:2],x[:,2]-np.c_[x[:,:2]-c0[:2],np.ones(len(x))]@c]; g.add(np.c_[L,np.zeros(len(L))],j)
        if j+1 in (10,30,60,100,150):
            v=g.get(); v=v[v[:,5]>=4]; ce=np.floor((v[:,:2]+E)/.05).astype(int); w=np.all((ce>=0)&(ce<240),1); p=ce[w,1]*240+ce[w,0]; z=v[w,2]; h=lambda m: np.bincount(p[m],minlength=57600).reshape(240,240)
            fl=h(np.abs(z)<=.03)>=3; lo=h((z>.03)&(z<=.06)); hi=h((z>.06)&(z<=1.9)); row=[]
            for r0,r1 in ((1,1.5),(1.5,2),(2,3)): m=fl&(rr>=r0)&(rr<r1); row.append((m.sum(),100*(m&(lo+hi>0)).sum()/max(m.sum(),1),100*(m&(lo>0)&(hi==0)).sum()/max(m.sum(),1)))
            print(f'   {j+1:3d} scans: rings 1-1.5/1.5-2/2-3 m  floor cells {[x[0] for x in row]}  blocked % {np.array([x[1] for x in row])}  only 3-6 cm % {np.array([x[2] for x in row])}')
