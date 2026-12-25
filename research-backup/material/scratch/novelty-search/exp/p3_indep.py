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
cen=lambda mk:(np.argwhere(mk)+0.5)*C+O; pos=T[j][:,:2,3]
# Independence test. Fit p(r) = per-scan hit probability on EVEN 20-s blocks, predict cumulative detection on ODD blocks assuming scans are independent (Poisson), compare with what happened.
eb=np.arange(0.5,6.01,0.25); TH=[3.0,2.5,2.0,1.5]
for name,mk in (('rope',rope),('control',ctrl)):
    id=np.flatnonzero(mk.ravel()); lut=np.full(N*N,-1); lut[id]=np.arange(len(id)); X=cen(mk); num=np.zeros(len(eb)-1); den=np.zeros(len(eb)-1); D=[]; Hh=[]; val=[i for i in range(len(ts)) if ok[i]]
    for i in val:
        d=np.hypot(*(X-pos[i]).T).astype(np.float32); hit=np.zeros(len(id),bool); hh=lut[hitsB[i]]; hit[hh[hh>=0]]=True; D.append(d); Hh.append(hit)
        if int((ts[i]-ts[0])//20)%2==0: b=np.digitize(d,eb)-1; g=(b>=0)&(b<len(den)); den+=np.bincount(b[g],minlength=len(den)); num+=np.bincount(b[g&hit],minlength=len(den))
    p=num/np.maximum(den,1); D=np.array(D); Hh=np.array(Hh); t=ts[val]; rows={th:[] for th in TH}
    # an approach: distance falls monotonically (0.5 s smoothing) from >=4 m to <=1.4 m; use only approaches whose closest point lies in an ODD block
    for c in range(len(id)):
        d=D[:,c]; near=np.flatnonzero(d<1.4)
        if len(near)==0: continue
        for seg in np.split(near,np.flatnonzero(np.diff(near)>20)+1):
            e=seg[0]; a=e
            while a>0 and d[a-1]<4.0 and e-a<300: a-=1
            if e-a<10 or int((t[e]-t[0])//20)%2==0: continue
            dd=d[a:e+1]; hh=Hh[a:e+1,c]; lam=np.cumsum(-np.log1p(-np.minimum(p[np.clip(np.digitize(dd,eb)-1,0,len(p)-1)],0.99))); cu=np.cumsum(hh)
            for th in TH:
                k=np.flatnonzero(dd<=th)
                if len(k): k=k[0]; rows[th].append((cu[k]>=1,cu[k]>=2,1-np.exp(-lam[k]),1-np.exp(-lam[k])*(1+lam[k]),c))
    print(name,'per-scan p(r) fitted on even blocks:',{f'{eb[k]:.2f}':round(float(p[k]),3) for k in range(2,12)})
    for th in TH:
        r=np.array(rows[th],float); 
        if len(r)==0: continue
        print(f'  before reaching {th} m: n={len(r)} approaches | P(>=1 hit) predicted {r[:,2].mean():.2f} observed {r[:,0].mean():.2f} | P(>=2 hits) predicted {r[:,3].mean():.2f} observed {r[:,1].mean():.2f} | miss rate (>=2) observed/predicted = {(1-r[:,1].mean())/max(1e-6,1-r[:,3].mean()):.2f}')
