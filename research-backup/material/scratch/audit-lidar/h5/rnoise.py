"""Range and angular noise from floor patches: var(dz_n) = sr^2 sin^2(inc) + (r*sa)^2 cos^2(inc). Validated on synthetic data with known noise."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B]
from harness import *
from scipy.optimize import nnls
def est(P,o,nm,patch=.30,rmax=4.0,nmin=40):
    d=P-o; r=np.linalg.norm(d,axis=1); hz=np.linalg.norm(d[:,:2],axis=1); k=(hz<rmax)&(hz>.5)&(np.abs(P[:,2])<.12); P,d,r,hz=P[k],d[k],r[k],hz[k]; c=np.floor(P[:,:2]/patch).astype(int); key=(c[:,0]+500)*1000+c[:,1]+500; s=np.argsort(key,kind='stable'); u,st=np.unique(key[s],return_index=True); en=np.r_[st[1:],len(s)]; rows=[];slopes=[];keep=[]
    for a,b in zip(st,en):
        i=s[a:b]
        if len(i)<nmin: continue
        A=np.c_[P[i][:,:2]-P[i][:,:2].mean(0),np.ones(len(i))]; w=np.ones(len(i),bool)
        for _ in range(6): x=np.linalg.lstsq(A[w],P[i][w,2],rcond=None)[0]; e=P[i][:,2]-A@x; m=1.4826*np.median(np.abs(e[w]-np.median(e[w]))); w2=np.abs(e)<4*max(m,.002); 
            
        w=w2; n=np.array([-x[0],-x[1],1]); n/=np.linalg.norm(n); sl=np.degrees(np.arccos(n[2]))
        if sl>4 or w.sum()<nmin: continue
        q=i[w]; en_=e[w]*n[2]; ci=np.abs((d[q]/r[q][:,None])@n); rows.append(np.c_[en_**2*(w.sum()/(w.sum()-3)),ci,r[q],hz[q]]); slopes.append(sl); keep.append(x[2])
    X=np.concatenate(rows); y=X[:,0]; M=np.c_[X[:,1]**2,(X[:,2]**2)*(1-X[:,1]**2)]; sol,_=nnls(M/np.maximum(y.std(),1e-12),y/np.maximum(y.std(),1e-12)); sr,sa=np.sqrt(sol)
    print(f'{nm:34s} patches {len(rows):4d} pts {len(X):6d}: sigma_range {1e3*sr:.1f} mm, sigma_angle {np.degrees(sa):.3f} deg; patch-mean height spread std {1e3*np.std(keep):.1f} mm; normal residual std {1e3*np.sqrt(y.mean()):.1f} mm')
    for lo,hi in ((.5,1),(1,1.5),(1.5,2),(2,3),(3,4)): m=(X[:,3]>=lo)&(X[:,3]<hi); m.sum()>100 and print(f'      ring {lo}-{hi} m: vertical std {1e3*np.sqrt(y[m].mean()):.1f} mm, equivalent range std {1e3*np.sqrt((y[m]/X[m,1]**2).mean()):.1f} mm, n {m.sum()}')
def static(data,st,h,i0,i1,truth=None):
    a=Flight(data,st,0.0); q=[]
    for i in range(i0,i1): f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); q.append(f['xyz'][(d>.38**2)&(d<10**2)].astype(float)@a.first_R.T)
    P=np.concatenate(q); k=np.abs(P[:,2]+h)<.15; A=np.c_[P[k][:,:2],np.ones(k.sum())]; c=np.linalg.lstsq(A,P[k][:,2],rcond=None)[0]
    for _ in range(10): w=np.abs(P[k][:,2]-A@c)<.04; c=np.linalg.lstsq(A[w],P[k][w,2],rcond=None)[0]
    return np.c_[P[:,:2],P[:,2]-np.c_[P[:,:2],np.ones(len(P))]@c],np.array([0,0,-c[2]])
if __name__=='__main__':
    for n,t in (('syn_office20','truth 20 mm / 0.10 deg'),('syn_office08','truth 8 mm / 0.05 deg')): P,o=static(f'{B}/data/{n}',6,1.236,0,55); est(P,o,n+' ('+t+')')
    P,o=static(f'{B}/data/gt1114',3.5,.868,2,33); est(P,o,'REAL GrandTour start 3 s, h=0.87 m')
    a=Flight(f'{B}/data/gt1114',3.5,0.0); T=np.load(f'{B}/out/gt1114_traj_d0.npz'); q=[]
    for i in range(3112,3262): f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); x,_=a.compensate(i,f[(d>.38**2)&(d<10**2)],T['Rf'][i]); q.append(x@T['Rf'][i].T+T['tf'][i])
    P=np.concatenate(q); c0=T['tf'][3112:3262].mean(0); P=P-c0; k=(np.abs(P[:,2]+.868)<.25)&(np.linalg.norm(P[:,:2],axis=1)<4); A=np.c_[P[k][:,:2],np.ones(k.sum())]; c=np.linalg.lstsq(A,P[k][:,2],rcond=None)[0]
    for _ in range(15): w=np.abs(P[k][:,2]-A@c)<.04; c=np.linalg.lstsq(A[w],P[k][w,2],rcond=None)[0]
    est(np.c_[P[:,:2],P[:,2]-np.c_[P[:,:2],np.ones(len(P))]@c],np.array([0,0,-c[2]]),'REAL GrandTour end 15 s'); print('   (end window sensor height above local floor %.3f m)'%-c[2])
