"""REAL public data (GrandTour 2024-11-11-16-14-23, inverted MID-360, car museum with rope barriers at ~0.55 m). NOT a G1.
Single-scan hit probability and first-detection range of ROPE cells vs CONTROL cells (vertically extended structure) as a function of horizontal distance.
Rope cell: 10 cm world cell hit in >=5 scans in band 0.48..0.64 m, never any return at 0.12..0.42 m in its 3x3 neighbourhood. Control: >=5 scans with z extent>=0.2 m in the 3x3 block.
Occlusion is NOT removed; the control group carries the same occlusion / field-of-view effects, so compare the two columns."""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
C=0.10; O=np.array([-20.,-20.]); N=700; band=[]; low=np.zeros((N,N),np.int32); ext=np.zeros((N,N),np.int32); cb=np.zeros((N,N),np.int32); hitsB=[None]*len(ts); hitsE=[None]*len(ts)
def cells(w): q=np.floor((w[:,:2]-O)/C).astype(int); return q
for c in range(int(np.ceil(len(ts)/CH[0]))):
    A=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
    for i in range(c*CH[0],min((c+1)*CH[0],len(ts))):
        if not ok[i]: continue
        p=A[i-c*CH[0],:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); p=p[(r>0.7)&(r<9)]; M=T[j[i]]; h=p@M[2,:3]+0.933; w=p@M[:3,:3].T+M[:3,3]; q=cells(w); m=((q>=1)&(q<N-1)).all(1); q=q[m]; h=h[m]; k=q[:,0]*N+q[:,1]
        b=np.unique(k[(h>0.48)&(h<0.64)]); hitsB[i]=b; cb.ravel()[b]+=1; l=np.unique(k[(h>0.12)&(h<0.42)]); low.ravel()[l]+=1; s=np.intersect1d(b,l); hitsE[i]=s; ext.ravel()[s]+=1
L3=sum(np.roll(np.roll(low,a,0),b,1) for a in (-1,0,1) for b in (-1,0,1)); rope=(cb>=5)&(L3==0); ctrl=(ext>=5); print('rope cells',rope.sum(),'control cells',ctrl.sum())
cen=lambda mk:(np.argwhere(mk)+0.5)*C+O; bins=np.arange(0.75,6.01,0.5); pos=T[j][:,:2,3]
for name,mk,H in (('rope',rope,hitsB),('control',ctrl,hitsB)):
    id=np.flatnonzero(mk.ravel()); lut=np.full(N*N,-1); lut[id]=np.arange(len(id)); X=cen(mk); num=np.zeros(len(bins)-1); den=np.zeros(len(bins)-1); first=[]; best=np.full(len(id),np.inf); cum=np.zeros(len(id)); fd=np.full(len(id),np.nan); inr=np.zeros(len(id),bool); entered=np.full(len(id),np.nan)
    for i in range(len(ts)):
        if not ok[i]: continue
        d=np.hypot(*(X-pos[i]).T); b=np.digitize(d,bins)-1; g=(b>=0)&(b<len(den)); den+=np.bincount(b[g],minlength=len(den)); hh=lut[H[i]]; hh=hh[hh>=0]; bb=b[hh]; bb=bb[(bb>=0)&(bb<len(den))]; num+=np.bincount(bb,minlength=len(den))
        # one approach = continuous stay within 6 m; record distance when cumulative hits first reach 2
        near=d<6; new=near&~inr; cum[new]=0; fd[new]=np.nan; best[new]=np.inf; best[near]=np.minimum(best[near],d[near]); hit=np.zeros(len(id),bool); hit[hh]=True; cum[near&hit]+=1; s=near&(cum>=2)&np.isnan(fd); fd[s]=d[s]
        out=inr&~near; first+= [(best[k],fd[k]) for k in np.flatnonzero(out)]; inr=near
    first+= [(best[k],fd[k]) for k in np.flatnonzero(inr)]; first=np.array(first)
    print(name,'P(hit in one 0.1 s scan) by distance bin',dict(zip([f'{a:.2f}-{a+0.5:.2f}' for a in bins[:-1]],(num/np.maximum(den,1)).round(3).tolist())))
    a=first[first[:,0]<1.5]; det=a[~np.isnan(a[:,1])]; print('  approaches that came within 1.5 m:',len(a),'detected (>=2 hits)',len(det),'  distance at first detection 10/25/50/75/90%:',np.percentile(det[:,1],[10,25,50,75,90]).round(2))
