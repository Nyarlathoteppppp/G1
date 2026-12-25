"""REAL public data (GrandTour 2024-11-11-16-14-23, ANYmal quadruped, inverted MID-360). NOT a G1.
Corridor-invalidation pilot, version 3: obstacle cell needs VERTICAL SUPPORT (3x3 cells: >=5 pts, z extent>=0.20 m in 0.15..1.5 m) so floating ghost lines do not count.
Reports overall rate, previously-observed-free share, later persistent/free share, and dumps events for visual inspection.  usage: python p1_hazard3.py <hist_scans>"""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
hist=int(sys.argv[1]); ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
C=0.10; HW=0.40; L=3.0; K=1<<20; W=140                                   # W: half size (cells) of the local grid = 14 m
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
pack=lambda ij:(ij[:,0]+K//2)*K+(ij[:,1]+K//2)
occ=[None]*len(ts); gnd=[None]*len(ts)
def dil3(A,f):
    B=A.copy()
    for ax in (0,1):
        B=f(f(B,np.roll(B,1,ax)),np.roll(B,-1,ax)) if f is not np.add else B+np.roll(B,1,ax)+np.roll(B,-1,ax)
    return B
for c in range(int(np.ceil(len(ts)/CH[0]))):
    A=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
    for i in range(c*CH[0],min((c+1)*CH[0],len(ts))):
        if not ok[i]: continue
        p=A[i-c*CH[0],:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); p=p[(r>0.9)&(r<12)]
        M=T[j[i]]; w=p@M[:3,:3].T+M[:3,3]; d=np.linalg.norm(w[:,:2]-M[:2,3],axis=1); near=d<3
        if near.sum()<200: continue
        g=np.percentile(w[near,2],5); h=w[:,2]-g; c0=np.floor(M[:2,3]/C).astype(np.int64)-W
        q=np.floor(w[:,:2]/C).astype(np.int64)-c0; m=((q>=0)&(q<2*W)).all(1)&(h>0.15)&(h<1.5); q=q[m]; hh=h[m]
        n=np.zeros((2*W,2*W)); lo=np.full((2*W,2*W),9.0); hi=np.full((2*W,2*W),-9.0); np.add.at(n,(q[:,0],q[:,1]),1); np.minimum.at(lo,(q[:,0],q[:,1]),hh); np.maximum.at(hi,(q[:,0],q[:,1]),hh)
        N3=dil3(n,np.add); L3=dil3(lo,np.minimum); H3=dil3(hi,np.maximum); o=(n>=1)&(N3>=5)&(H3-L3>=0.20); occ[i]=pack(np.argwhere(o)+c0)
        k=np.abs(h)<0.12; gnd[i]=np.unique(pack(np.floor(w[k,:2]/C).astype(np.int64)))
s=np.arange(0.5,L+1e-6,C/2); v=np.arange(-HW,HW+1e-6,C/2); arcs=[]
for a in np.linspace(-0.6,0.6,13):
    th=a*s; x=s if abs(a)<1e-6 else np.sin(th)/a; y=0*s if abs(a)<1e-6 else (1-np.cos(th))/a
    arcs.append(np.stack([x[:,None]-np.sin(th)[:,None]*v,y[:,None]+np.cos(th)[:,None]*v],-1).reshape(-1,2))
pos=np.array([T[jj][:3,3] for jj in j]); taus=[0.5,1,2,3,5]; cat=lambda X: np.unique(np.concatenate(X)) if len(X) else np.zeros(0,np.int64)
for state in ('moving','still'):
    cnt={t:[0,0,0,0,0] for t in taus}; bl={t:{} for t in taus}; ev=[]; rec=[]
    for i in range(max(60,hist),len(ts)-160,5):
        if occ[i] is None: continue
        a,b=max(0,i-5),min(len(ts)-1,i+5); dv=pos[b,:2]-pos[a,:2]; sp=np.linalg.norm(dv)/(ts[b]-ts[a])
        if (state=='moving' and sp<0.3) or (state=='still' and sp>0.05): continue
        f=dv if state=='moving' else T[j[i]][:2,0]; psi=np.arctan2(f[1],f[0]); R=np.array([[np.cos(psi),-np.sin(psi)],[np.sin(psi),np.cos(psi)]])
        old=cat([occ[q] for q in range(i-hist,i+1) if occ[q] is not None]); og=cat([gnd[q] for q in range(i-hist,i+1) if gnd[q] is not None]); ox,oy=old//K-K//2,old%K-K//2
        dl=np.unique(np.concatenate([pack(np.c_[ox+dx,oy+dy]) for dx in range(-3,4) for dy in range(-3,4)])); free=[]
        for P in arcs:
            q=np.unique(pack(np.floor((P@R.T+pos[i,:2])/C).astype(np.int64)))
            if not np.isin(q,old).any(): free.append(q[~np.isin(q,dl)])
        if not free: continue
        for t in taus:
            e=i+int(round(t*10)); X=[occ[q] for q in range(i+1,e+1) if occ[q] is not None]; u,n=np.unique(np.concatenate(X),return_counts=True); u=u[n>=2]
            F=[occ[q] for q in range(e+20,min(e+120,len(ts))) if occ[q] is not None]; fu,fn=np.unique(np.concatenate(F),return_counts=True); fu=fu[fn>=5]; hit=False
            for q in free:
                h=q[np.isin(q,u)]; B=bl[t].setdefault(int((ts[i]-ts[0])//20),[0,0]); B[1]+=1; cnt[t][0]+=1
                if len(h): B[0]+=1; cnt[t][1]+=1; cnt[t][2]+=np.isin(h,og).any(); cnt[t][3]+=np.isin(h,fu).any(); hit=True
            if t==2 and hit: 
                ev.append(ts[i]); U=cat(free); h=U[np.isin(U,u)]
                for q in range(i+1,e+1):
                    if occ[q] is None: continue
                    k=occ[q][np.isin(occ[q],h)]
                    if len(k): Rq=T[j[q]][:3,:3]; f2=Rq[:2,0]/np.linalg.norm(Rq[:2,0]); xy=np.c_[k//K-K//2+0.5,k%K-K//2+0.5]*C-pos[q,:2]; rec+=[(q,xx@f2,xx@np.array([-f2[1],f2[0]])) for xx in xy]
    rng=np.random.default_rng(0); print(f'== {state}, memory {hist/10:.0f} s')
    for t in taus:
        c=cnt[t]; b=np.array(list(bl[t].values()),float); bs=[(lambda s:s[:,0].sum()/s[:,1].sum())(b[rng.integers(0,len(b),len(b))]) for _ in range(2000)]
        print(f'  tau {t}s: {100*c[1]/c[0]:.1f}% [block bootstrap 95% {100*np.percentile(bs,2.5):.1f}-{100*np.percentile(bs,97.5):.1f}] n={c[0]} | previously seen as ground {100*c[2]/max(1,c[1]):.0f}% | still occupied later {100*c[3]/max(1,c[1]):.0f}%')
    ev=np.array(ev); 
    if len(ev): G=np.split(ev,np.where(np.diff(ev)>3)[0]+1); print('  distinct 2 s events:',len(G),[round(float(e[0]-ts[0])) for e in G])
    np.save(f'off3_{state}_{hist}.npy',np.array(rec))
