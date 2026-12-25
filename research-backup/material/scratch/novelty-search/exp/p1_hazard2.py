"""REAL public data (GrandTour 2024-11-11-16-14-23, ANYmal quadruped, inverted MID-360). NOT a G1.
Decomposes the 'new evidence invalidates the corridor' event of p1_hazard.py:
 (a) offending cell was OBSERVED FREE before (ground seen in that cell in memory and no obstacle)  vs  never observed (unknown)
 (b) offending cell is TRANSIENT (no longer hit although re-observed as ground later) vs PERSISTENT
 (c) sensitivity to obstacle band lower limit (0.30 m vs 0.50 m) to test ground-height artefacts
usage: python p1_hazard2.py <hmin> <hist_scans>"""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
HMIN=float(sys.argv[1]); hist=int(sys.argv[2])
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
C=0.10; HW=0.40; L=3.0; K=1<<20
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
def pack(ij): return (ij[:,0]+K//2)*K+(ij[:,1]+K//2)
occ=[None]*len(ts); gnd=[None]*len(ts); gh=np.full(len(ts),np.nan)
for c in range(int(np.ceil(len(ts)/CH[0]))):
    f=D+f'points/{c}.0.0'
    if not os.path.exists(f): continue
    A=np.frombuffer(cod.decode(open(f,'rb').read()),'<f4').reshape(CH)
    for i in range(c*CH[0],min((c+1)*CH[0],len(ts))):
        if not ok[i]: continue
        p=A[i-c*CH[0],:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); p=p[(r>0.9)&(r<12)]
        M=T[j[i]]; w=p@M[:3,:3].T+M[:3,3]; d=np.linalg.norm(w[:,:2]-M[:2,3],axis=1)
        near=d<3; g=np.percentile(w[near,2],5) if near.sum()>200 else np.nan
        if not np.isfinite(g): continue
        gh[i]=g-M[2,3]; h=w[:,2]-g
        o=w[(h>HMIN)&(h<1.5)]; k,n=np.unique(pack(np.floor(o[:,:2]/C).astype(np.int64)),return_counts=True); occ[i]=k[n>=2]
        q=w[np.abs(h)<0.12]; gnd[i]=np.unique(pack(np.floor(q[:,:2]/C).astype(np.int64)))
print(f'hmin {HMIN} hist {hist}: ground height below lidar, median {np.nanmedian(gh):.3f} m, 5-95% {np.nanpercentile(gh,5):.3f}..{np.nanpercentile(gh,95):.3f}')
s=np.arange(0.5,L+1e-6,C/2); v=np.arange(-HW,HW+1e-6,C/2); arcs=[]
for a in np.linspace(-0.6,0.6,13):
    th=a*s; x=s if abs(a)<1e-6 else np.sin(th)/a; y=0*s if abs(a)<1e-6 else (1-np.cos(th))/a
    arcs.append(np.stack([x[:,None]-np.sin(th)[:,None]*v,y[:,None]+np.cos(th)[:,None]*v],-1).reshape(-1,2))
pos=np.array([T[jj][:3,3] for jj in j]); taus=[0.5,1,2,3,5]
cnt={t:dict(n=0,bad=0,seen=0,trans=0,pers=0,unk_only=0) for t in taus}; cov=[]; blocks={t:{} for t in taus}
cat=lambda X: np.unique(np.concatenate(X)) if len(X) else np.zeros(0,np.int64)
for i in range(max(60,hist),len(ts)-160,5):
    if occ[i] is None: continue
    a,b=max(0,i-5),min(len(ts)-1,i+5); dv=pos[b,:2]-pos[a,:2]; sp=np.linalg.norm(dv)/(ts[b]-ts[a])
    if sp<0.3: continue
    psi=np.arctan2(dv[1],dv[0]); R=np.array([[np.cos(psi),-np.sin(psi)],[np.sin(psi),np.cos(psi)]])
    old=cat([occ[q] for q in range(i-hist,i+1) if occ[q] is not None]); og=cat([gnd[q] for q in range(i-hist,i+1) if gnd[q] is not None])
    ox,oy=old//K-K//2,old%K-K//2; dil=np.unique(np.concatenate([pack(np.c_[ox+dx,oy+dy]) for dx in range(-3,4) for dy in range(-3,4)]))
    free=[]
    for P in arcs:
        q=np.unique(pack(np.floor((P@R.T+pos[i,:2])/C).astype(np.int64)))
        if not np.isin(q,old).any(): cov.append(np.isin(q,og).mean()); free.append(q[~np.isin(q,dil)])
    if not free: continue
    for t in taus:
        e=i+int(round(t*10)); u,n=np.unique(np.concatenate([occ[q] for q in range(i+1,e+1) if occ[q] is not None]),return_counts=True); u=u[n>=2]
        # persistence: within the 10 s after the window, is the offending cell hit again as obstacle in >=5 scans?
        fu,fn=np.unique(np.concatenate([occ[q] for q in range(e+20,min(e+120,len(ts))) if occ[q] is not None] or [np.zeros(0,np.int64)]),return_counts=True); fu=fu[fn>=5]
        fg=cat([gnd[q] for q in range(e+20,min(e+120,len(ts))) if gnd[q] is not None])
        for q in free:
            cnt[t]['n']+=1; h=q[np.isin(q,u)]
            blk=int((ts[i]-ts[0])//20); B=blocks[t].setdefault(blk,[0,0]); B[1]+=1
            if len(h)==0: continue
            B[0]+=1; cnt[t]['bad']+=1; seen=np.isin(h,og).any(); cnt[t]['seen']+=seen; cnt[t]['unk_only']+=(not seen)
            if np.isin(h,fu).any(): cnt[t]['pers']+=1
            elif np.isin(h,fg).any(): cnt[t]['trans']+=1
print('ground-observed fraction of the free corridors at t0: median %.2f, 5%% %.2f'%(np.median(cov),np.percentile(cov,5)))
rng=np.random.default_rng(0)
for t in taus:
    c=cnt[t]; bl=np.array(list(blocks[t].values()),float); bs=[(lambda s:s[:,0].sum()/s[:,1].sum())(bl[rng.integers(0,len(bl),len(bl))]) for _ in range(2000)]
    print(f"tau {t}s invalidated {100*c['bad']/c['n']:.1f}% [block-bootstrap 95% {100*np.percentile(bs,2.5):.1f}-{100*np.percentile(bs,97.5):.1f}] of {c['n']} | of these: cell previously observed as ground {100*c['seen']/max(1,c['bad']):.0f}%, never observed {100*c['unk_only']/max(1,c['bad']):.0f}% | later persistent {100*c['pers']/max(1,c['bad']):.0f}%, later free again {100*c['trans']/max(1,c['bad']):.0f}%, not re-observed {100*(c['bad']-c['pers']-c['trans'])/max(1,c['bad']):.0f}%")
