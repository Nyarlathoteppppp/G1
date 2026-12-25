"""REAL public data (GrandTour 2024-11-11-16-14-23, ANYmal). Where (in robot heading frame) and how tall are the hits that invalidate a corridor? distinct events?"""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
C=0.10; HW=0.40; L=3.0; K=1<<20; hist=100; tau=2.0
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
def pack(ij): return (ij[:,0]+K//2)*K+(ij[:,1]+K//2)
occ=[None]*len(ts); top=[None]*len(ts)
for c in range(int(np.ceil(len(ts)/CH[0]))):
    A=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
    for i in range(c*CH[0],min((c+1)*CH[0],len(ts))):
        if not ok[i]: continue
        p=A[i-c*CH[0],:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); p=p[(r>0.9)&(r<12)]
        M=T[j[i]]; w=p@M[:3,:3].T+M[:3,3]; d=np.linalg.norm(w[:,:2]-M[:2,3],axis=1); near=d<3
        if near.sum()<200: continue
        g=np.percentile(w[near,2],5); h=w[:,2]-g; s=(h>0.3)&(h<2.0); k=pack(np.floor(w[s,:2]/C).astype(np.int64)); b=(h[s]<1.5)
        u,inv=np.unique(k,return_inverse=True); n=np.bincount(inv,b); mx=np.full(len(u),-1.0); np.maximum.at(mx,inv,h[s]); mm=n>=2; occ[i]=u[mm]; top[i]=mx[mm]
pos=np.array([T[jj][:3,3] for jj in j]); s=np.arange(0.5,L+1e-6,C/2); v=np.arange(-HW,HW+1e-6,C/2); arcs=[]
for a in np.linspace(-0.6,0.6,13):
    th=a*s; x=s if abs(a)<1e-6 else np.sin(th)/a; y=0*s if abs(a)<1e-6 else (1-np.cos(th))/a
    arcs.append(np.stack([x[:,None]-np.sin(th)[:,None]*v,y[:,None]+np.cos(th)[:,None]*v],-1).reshape(-1,2))
cat=lambda X: np.unique(np.concatenate(X)); rec=[]; inst=[]
for i in range(hist,len(ts)-60,5):
    if occ[i] is None: continue
    a,b=max(0,i-5),min(len(ts)-1,i+5); dv=pos[b,:2]-pos[a,:2]; sp=np.linalg.norm(dv)/(ts[b]-ts[a])
    if sp<0.3: continue
    psi=np.arctan2(dv[1],dv[0]); R=np.array([[np.cos(psi),-np.sin(psi)],[np.sin(psi),np.cos(psi)]])
    old=cat([occ[q] for q in range(i-hist,i+1) if occ[q] is not None]); ox,oy=old//K-K//2,old%K-K//2
    dil=np.unique(np.concatenate([pack(np.c_[ox+dx,oy+dy]) for dx in range(-3,4) for dy in range(-3,4)])); U=[]
    for P in arcs:
        q=np.unique(pack(np.floor((P@R.T+pos[i,:2])/C).astype(np.int64)))
        if not np.isin(q,old).any(): U.append(q[~np.isin(q,dil)])
    if not U: continue
    U=cat(U); e=i+int(tau*10); allk=np.concatenate([occ[q] for q in range(i+1,e+1) if occ[q] is not None]); u,n=np.unique(allk,return_counts=True); u=u[n>=2]; h=U[np.isin(U,u)]
    inst.append((ts[i],len(h)>0))
    for q in range(i+1,e+1):
        if occ[q] is None: continue
        m=np.isin(occ[q],h)
        if not m.any(): continue
        k=occ[q][m]; xy=np.c_[k//K-K//2+0.5,k%K-K//2+0.5]*C-pos[q,:2]; Rq=T[j[q]][:3,:3]; f=Rq[:2,0]/np.linalg.norm(Rq[:2,0])
        fx=xy@f; fy=xy@np.array([-f[1],f[0]]); rec+= [(ts[i],ts[q]-ts[i],fx[l],fy[l],top[q][m][l]) for l in range(len(k))]
rec=np.array(rec); inst=np.array(inst,float); r=np.hypot(rec[:,2],rec[:,3]); az=np.degrees(np.arctan2(rec[:,3],rec[:,2]))
print('offending hits',len(rec),' range at hit time: 5/25/50/75/95%',np.percentile(r,[5,25,50,75,95]).round(2))
print('azimuth rel. body x-axis (deg) histogram [-180..180 step 45]:',np.histogram(az,bins=np.arange(-180,181,45))[0].tolist())
print('top height of offending cells 10/50/90%:',np.percentile(rec[:,4],[10,50,90]).round(2),' fraction with top>1.2 m:',(rec[:,4]>1.2).mean().round(2))
bad=inst[inst[:,1]>0,0]; ev=np.split(bad,np.where(np.diff(bad)>3.0)[0]+1); print('instants',len(inst),'bad',len(bad),'distinct events (gap>3 s):',len(ev),'durations',[round(float(e[-1]-e[0]),1) for e in ev]); print('event start times since start:',[round(float(e[0]-ts[0]),0) for e in ev])
np.save('offenders.npy',rec)
