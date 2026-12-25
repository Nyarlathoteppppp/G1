"""Conservative version of p3_beams2.py: a rope point counts as detected if ANY return lies within 15 cm of it (tolerates pose drift, sag, range error). Same data (REAL, public, quadruped)."""
import sys, numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from dsk import *
C=0.10; O=np.array([-20.,-20.]); N=700; cb=np.zeros((N,N),np.int32); low=np.zeros((N,N),np.int32); sz=np.zeros((N*N,3)); sq=np.zeros(N*N); nz=np.zeros(N*N); ctl=np.zeros((N,N),np.int32); cz=np.zeros((N*N,3)); cn=np.zeros(N*N)
for i,M,p in scans(rmax=6.0,step=2):
    w=p@M[:3,:3].T+M[:3,3]; h=w[:,2]-M[2,3]+0.933; q=np.floor((w[:,:2]-O)/C).astype(int); m=((q>=1)&(q<N-1)).all(1)&(h>0.12)&(h<0.64); k=q[m,0]*N+q[m,1]; h=h[m]; w=w[m]; s=(h>0.48)
    a=np.unique(k[s]); b=np.unique(k[h<0.42]); cb.ravel()[a]+=1; low.ravel()[b]+=1; np.add.at(sz,k[s],w[s]); np.add.at(sq,k[s],w[s,2]**2); np.add.at(nz,k[s],1); ctl.ravel()[np.intersect1d(a,b)]+=1
L3=sum(np.roll(np.roll(low,a,0),b,1) for a in (-1,0,1) for b in (-1,0,1)); id=np.flatnonzero(((cb>=4)&(L3==0)).ravel()); mu=sz[id]/nz[id,None]; sd=np.sqrt(np.maximum(0,sq[id]/nz[id]-mu[:,2]**2)); Xr=mu[sd<0.03][::3]
ic=np.flatnonzero((ctl>=8).ravel()); Xc=(sz[ic]/nz[ic,None])[::10]
print('rope points',len(Xr),'control points (solid structure at the same height)',len(Xc))
for name,X in (('rope',Xr),('control',Xc)):
    rec=[]
    for i,M,p in scans(rmin=0.7,rmax=12.0):
        Xl=(X-M[:3,3])@M[:3,:3]; R=np.linalg.norm(Xl,axis=1); v=np.flatnonzero((R>0.9)&(R<4.0))
        if len(v)==0: continue
        L=np.linalg.norm(p,axis=1); u=p/L[:,None]; el=np.degrees(np.arcsin(np.clip(u@M[2,:3],-1,1))); s=(el>-35)&(el<-2); q=p[s]; u=u[s]; L=L[s]
        sp=Xl[v]@u.T; perp2=np.maximum(0,(R[v]**2)[:,None]-sp**2); near=(sp>0)&(perp2<0.05**2); pas=(near&(L[None]-sp>0.15)).sum(1)
        d2=(R[v]**2)[:,None]-2*sp*L[None]+L[None]**2; hit=(d2<0.15**2).sum(1); g=(hit+pas)>0; rec.append(np.c_[v[g],np.full(g.sum(),i),R[v][g],hit[g],pas[g]])
    r=np.concatenate(rec); np.save(f'p3_robust_{name}.npy',r); b=np.arange(1.0,4.01,0.5); out={w:[] for w in (5,10,20)}; bf=[]
    for v in np.unique(r[:,0]):
        x=r[r[:,0]==v]; x=x[np.argsort(x[:,1])]
        for s in np.split(x,np.flatnonzero(np.diff(x[:,1])>30)+1):
            f=np.flatnonzero(s[:,3]>0)
            if len(f): bf.append(s[:f[0]+1,4].sum())
            for win in out:
                w=((s[:,1]-s[0,1])//win).astype(int)
                for k in np.unique(w): y=s[w==k]; out[win].append((y[:,4].sum(),y[:,3].sum()==0,y[:,3].sum()<3,y[:,2].mean(),len(y)))
    print(f'== {name}: free votes before the first return within 15 cm, 25/50/75/90%:',np.percentile(bf,[25,50,75,90]).round(0))
    for win in out:
        w=np.array(out[win],float); f=w[:,4]>=0.6*win
        for lab,c in (('no return',1),('<3 returns',2)): print(f'  dwell {win/10:.1f} s, P({lab} within 15 cm) by range:',{f'{a:.1f}-{a+0.5:.1f}':(round(float(w[(w[:,3]>=a)&(w[:,3]<a+0.5)&f,c].mean()),2),int(((w[:,3]>=a)&(w[:,3]<a+0.5)&f).sum())) for a in b[:-1]})
