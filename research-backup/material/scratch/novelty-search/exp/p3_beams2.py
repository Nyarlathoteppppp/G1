"""REAL public data (GrandTour 2024-11-11-16-14-23, ANYmal, inverted MID-360, rope barriers ~0.55 m). NOT a G1.  Deskewed points, per-point ray origins.
'free vote' = beam crossed the rope voxel and returned from >=0.15 m behind it; 'hit' = beam returned from inside it. Occluded scans contribute nothing."""
import sys, numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from dsk import *
from dsk import scans
C=0.10; O=np.array([-20.,-20.]); N=700; cb=np.zeros((N,N),np.int32); low=np.zeros((N,N),np.int32); sz=np.zeros((N*N,3)); sq=np.zeros(N*N); nz=np.zeros(N*N)
for i,M,p in scans(rmax=6.0,step=2):
    w=p@M[:3,:3].T+M[:3,3]; h=w[:,2]-M[2,3]+0.933; q=np.floor((w[:,:2]-O)/C).astype(int); m=((q>=1)&(q<N-1)).all(1)&(h>0.12)&(h<0.64); k=q[m,0]*N+q[m,1]; h=h[m]; w=w[m]; s=(h>0.48)
    cb.ravel()[np.unique(k[s])]+=1; low.ravel()[np.unique(k[h<0.42])]+=1; np.add.at(sz,k[s],w[s]); np.add.at(sq,k[s],w[s,2]**2); np.add.at(nz,k[s],1)
L3=sum(np.roll(np.roll(low,a,0),b,1) for a in (-1,0,1) for b in (-1,0,1)); id=np.flatnonzero(((cb>=4)&(L3==0)).ravel()); mu=sz[id]/nz[id,None]; sd=np.sqrt(np.maximum(0,sq[id]/nz[id]-mu[:,2]**2)); g=sd<0.03; X=mu[g][::3]; print('rope cells',len(id),'vertically thin (z std<3 cm)',g.sum(),'used',len(X),' z std median (cm)',(100*np.median(sd)).round(1))
rec={0.10:[],0.05:[]}
for i,M,p in scans(rmin=0.7,rmax=12.0):
    Xl=(X-M[:3,3])@M[:3,:3]; R=np.linalg.norm(Xl,axis=1); v=np.flatnonzero((R>0.9)&(R<4.0))
    if len(v)==0: continue
    # per-point origin in the scan-stamp frame: constant-velocity approximation from the next pose
    k=np.searchsorted(tl,ts[i]); k=min(max(k,0),len(tl)-2); vel=(T[k+1,:3,3]-T[k,:3,3])@M[:3,:3]; f=np.linspace(0,1,len(p))[:,None]; o=vel*f
    d=p-o; L=np.linalg.norm(d,axis=1); u=d/L[:,None]; e=np.degrees(np.arcsin(np.clip(u@(M[2,:3]),-1,1))); s=(e>-32)&(e<-3); u=u[s];L=L[s];o=o[s]
    x2=(Xl[v]**2).sum(1)[:,None]-2*Xl[v]@o.T+(o**2).sum(1)[None]; sp=Xl[v]@u.T-(o*u).sum(1)[None]; perp=np.sqrt(np.maximum(0,x2-sp**2)); dr=L[None]-sp
    for vs in rec:
        near=(sp>0)&(perp<vs/2); hit=(near&(np.abs(dr)<=max(vs,0.08))).sum(1); pas=(near&(dr>0.15)).sum(1); g=(hit+pas)>0; rec[vs].append(np.c_[v[g],np.full(g.sum(),i),R[v][g],hit[g],pas[g]])
b=np.arange(1.0,4.01,0.5)
for vs in rec:
    r=np.concatenate(rec[vs]); np.save(f'p3_beams2_{int(vs*100)}.npy',r); print(f'==== voxel {vs*100:.0f} cm'); Q=[]
    for a in b[:-1]:
        m=(r[:,2]>=a)&(r[:,2]<a+0.5); H,P=r[m,3].sum(),r[m,4].sum(); Q.append(H/max(1,H+P)); print(f'  {a:.1f}-{a+0.5:.1f} m: crossing beams/scan {(r[m,3]+r[m,4]).mean():.2f}, hit fraction q={Q[-1]:.3f}')
    bf=[];rg=[]; W={}
    for v in np.unique(r[:,0]):
        x=r[r[:,0]==v]; x=x[np.argsort(x[:,1])]
        for s in np.split(x,np.flatnonzero(np.diff(x[:,1])>30)+1):
            f=np.flatnonzero(s[:,3]>0)
            if len(f): bf.append(s[:f[0]+1,4].sum()); rg.append(s[f[0],2])
            for win in (5,10,20):
                w=((s[:,1]-s[0,1])//win).astype(int)
                for k in np.unique(w): y=s[w==k]; nn=y[:,3]+y[:,4]; q=np.interp(y[:,2],b[:-1]+0.25,Q); W.setdefault(win,[]).append((nn.sum(),np.exp((nn*np.log1p(-q)).sum()),y[:,3].sum()==0,y[:,2].mean()))
    bf=np.array(bf); print('  approaches with a hit',len(bf),'| free votes before first hit 25/50/75/90%',np.percentile(bf,[25,50,75,90]).round(0),'| >=20 free votes first:',(bf>=20).mean().round(2))
    w=np.array(W[10],float); print('  1 s windows, P(no hit): independent-beam prediction vs observed')
    for lo,hi in ((3,6),(6,12),(12,25),(25,50),(50,9999)):
        m=(w[:,0]>=lo)&(w[:,0]<hi); 
        if m.sum()>20: print(f'    crossing beams {lo}-{hi-1}: n={m.sum()}, predicted {w[m,1].mean():.3f}, observed {w[m,2].mean():.3f}')
    for win in (5,10,20):
        w=np.array(W[win],float); print(f'  dwell {win/10:.1f} s, P(rope voxel still never hit) by range:',{f'{a:.1f}-{a+0.5:.1f}':round(float(w[(w[:,3]>=a)&(w[:,3]<a+0.5),2].mean()),2) for a in b[:-1]})
