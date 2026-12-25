"""REAL public data (GrandTour 2024-11-11-16-14-23, ANYmal, inverted MID-360, museum rope barriers ~0.55 m). NOT a G1.
Runs the project's compiled LocalMap (copy of realtime/_core, commit 973f58c) on deskewed scans and asks: is the grid cell of a rope point labelled OBSTACLE?
Control = solid structure at the same height. 3x3 cell neighbourhood (8 cm cells) is accepted, so pose drift / sag up to ~12 cm is tolerated."""
import sys, numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/corecopy'); from dsk import *
from realtime import _core
H=0.933
def refs():
    C=0.10; O=np.array([-20.,-20.]); N=700; cb=np.zeros((N,N),np.int32); low=np.zeros((N,N),np.int32); sz=np.zeros((N*N,3)); sq=np.zeros(N*N); nz=np.zeros(N*N); ctl=np.zeros((N,N),np.int32)
    for i,M,p in scans(rmax=6.0,step=2):
        w=p@M[:3,:3].T+M[:3,3]; h=w[:,2]-M[2,3]+H; q=np.floor((w[:,:2]-O)/C).astype(int); m=((q>=1)&(q<N-1)).all(1)&(h>0.12)&(h<0.64); k=q[m,0]*N+q[m,1]; h=h[m]; w=w[m]; s=(h>0.48)
        a=np.unique(k[s]); b=np.unique(k[h<0.42]); cb.ravel()[a]+=1; low.ravel()[b]+=1; np.add.at(sz,k[s],w[s]); np.add.at(sq,k[s],w[s,2]**2); np.add.at(nz,k[s],1); ctl.ravel()[np.intersect1d(a,b)]+=1
    L3=sum(np.roll(np.roll(low,a,0),b,1) for a in (-1,0,1) for b in (-1,0,1)); id=np.flatnonzero(((cb>=4)&(L3==0)).ravel()); mu=sz[id]/nz[id,None]; sd=np.sqrt(np.maximum(0,sq[id]/nz[id]-mu[:,2]**2))
    ic=np.flatnonzero((ctl>=8).ravel()); return mu[sd<0.03][::3],(sz[ic]/nz[ic,None])[::10]
Xr,Xc=refs(); print('rope points',len(Xr),'control points',len(Xc))
variants={'obstacle_hold=2.0 only':dict(obstacle_hold=2.0),'miss=-0.10 (slower clearing)':dict(miss=-0.10),'miss=-0.10 + hold 2 s + hit_in_free=0.85':dict(miss=-0.10,obstacle_hold=2.0,hit_in_free=0.85)}
b=np.array([0.9,1.5,2.0,2.5,3.0,4.0]); B=[f'{x:.1f}-{y:.1f}' for x,y in zip(b[:-1],b[1:])]
for name,kw in variants.items():
    c=_core.LocalMapConfig(); [setattr(c,k,v) for k,v in kw.items()]; m=_core.LocalMap(c); rec={'rope':[],'control':[]}; ms=[]
    for i,M,p in scans(rmin=0.7,rmax=12.0):
        w=(p@M[:3,:3].T+M[:3,3]).astype(np.float32); o=M[:3,3].copy(); f=o-[0,0,H]
        if i<5: m.assume_free(f[0],f[1],0.9,f[2])
        st=m.update(float(ts[i]-ts[0]),np.ascontiguousarray(w),o,f); ms.append(st.ms_total); S=m.state; g=np.asarray(m.grid_origin)
        obs=S==2; n=np.zeros_like(obs)
        for a in (-1,0,1):
            for d in (-1,0,1): n|=np.roll(np.roll(obs,a,0),d,1)
        for lab,X in (('rope',Xr),('control',Xc)):
            R=np.linalg.norm(X-o,axis=1); v=np.flatnonzero((R>0.9)&(R<4.0)); ij=np.floor((X[v,:2]-g)/c.cell).astype(int); ok=((ij>=0)&(ij<[S.shape[1],S.shape[0]])).all(1); v=v[ok]; ij=ij[ok]
            rec[lab].append(np.c_[v,np.full(len(v),i),R[v],n[ij[:,1],ij[:,0]],S[ij[:,1],ij[:,0]]])
    print(f'== {name}: update ms p50/p95 {np.percentile(ms,50):.1f}/{np.percentile(ms,95):.1f}')
    for lab in rec:
        r=np.concatenate(rec[lab]); np.save(f'p3_localmapB_{lab}_{list(variants).index(name)}.npy',r)
        # hazard: rope cell (3x3) not obstacle AND cell itself labelled FREE
        print(f'   {lab:8s} share of scans labelled OBSTACLE by range:',{k:round(float(r[(r[:,2]>=x)&(r[:,2]<y),3].mean()),2) for k,x,y in zip(B,b[:-1],b[1:])},'| labelled FREE (no obstacle in 3x3):',{k:round(float(((r[:,3]==0)&(r[:,4]==1))[(r[:,2]>=x)&(r[:,2]<y)].mean()),2) for k,x,y in zip(B,b[:-1],b[1:])})
