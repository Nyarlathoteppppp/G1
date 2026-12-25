"""REAL public data (GrandTour 2024-11-11-16-14-23, inverted MID-360, rope barriers ~0.55 m). NOT a G1.
For each ROPE voxel (10 cm cube centred on the mean rope hit) count, per scan, beams that crossed it and returned from >=0.15 m behind (= 'free' votes) and beams that hit it.
Occluded scans contribute nothing, so this is the same evidence a ray-casting / Lambda-Field map would use.  Reports hit fraction q(range), free votes collected before the first hit, and P(0 hits | n beams) vs the independent-beam prediction."""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
C=0.10; O=np.array([-20.,-20.]); N=700; cb=np.zeros((N,N),np.int32); low=np.zeros((N,N),np.int32); sz=np.zeros((N*N,3)); nz=np.zeros(N*N)
def chunks():
    for c in range(int(np.ceil(len(ts)/CH[0]))):
        A=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
        for i in range(c*CH[0],min((c+1)*CH[0],len(ts))):
            if ok[i]: yield i,A[i-c*CH[0],:valid[i]].astype(np.float64)
for i,p in chunks():
    r=np.linalg.norm(p,axis=1); p=p[(r>0.7)&(r<6)]; M=T[j[i]]; w=p@M[:3,:3].T+M[:3,3]; h=w[:,2]-M[2,3]+0.933; q=np.floor((w[:,:2]-O)/C).astype(int); m=((q>=1)&(q<N-1)).all(1); k=q[m,0]*N+q[m,1]; h=h[m]; w=w[m]
    s=(h>0.48)&(h<0.64); b=np.unique(k[s]); cb.ravel()[b]+=1; low.ravel()[np.unique(k[(h>0.12)&(h<0.42)])]+=1; np.add.at(sz,k[s],w[s]); np.add.at(nz,k[s],1)
L3=sum(np.roll(np.roll(low,a,0),b,1) for a in (-1,0,1) for b in (-1,0,1)); id=np.flatnonzero(((cb>=5)&(L3==0)).ravel()); X=(sz[id]/nz[id,None])[::2]; print('rope voxels used',len(X))
rec=[]                                                              # voxel, scan, range, hits, passes
for i,p in chunks():
    M=T[j[i]]; Xl=(X-M[:3,3])@M[:3,:3]; R=np.linalg.norm(Xl,axis=1); v=np.flatnonzero((R>0.9)&(R<4.5))
    if len(v)==0: continue
    r=np.linalg.norm(p,axis=1); s=r>0.7; p=p[s]; r=r[s]; u=p/r[:,None]; dirs=Xl[v]/R[v,None]; cs=dirs@u.T                      # cos angle voxel-beam
    perp=R[v,None]*np.sqrt(np.maximum(0,1-cs**2)); near=(cs>0)&(perp<0.05); dr=r[None]-R[v,None]*cs
    hit=(near&(np.abs(dr)<=0.10)).sum(1); pas=(near&(dr>0.15)).sum(1); g=(hit+pas)>0; rec.append(np.c_[v[g],np.full(g.sum(),i),R[v][g],hit[g],pas[g]])
rec=np.concatenate(rec); np.save('p3_beams.npy',rec); b=np.arange(1.0,4.6,0.5)
print('range bin: beams crossing voxel per scan (when visible), hit fraction q')
for a in b[:-1]:
    m=(rec[:,2]>=a)&(rec[:,2]<a+0.5); H,P=rec[m,3].sum(),rec[m,4].sum(); print(f'  {a:.1f}-{a+0.5:.1f} m: beams/scan {(rec[m,3]+rec[m,4]).mean():.2f}, q={H/max(1,H+P):.3f} (hits {int(H)}, passes {int(P)}, scans {m.sum()})')
# free votes before first hit, per voxel approach (gap > 3 s starts a new approach); only approaches with at least one hit
bf=[];rg=[]; pred=[];obs=[];nb=[]
qfun=lambda R: np.interp(R,b[:-1]+0.25,[ (lambda m: rec[m,3].sum()/max(1,(rec[m,3]+rec[m,4]).sum()))((rec[:,2]>=a)&(rec[:,2]<a+0.5)) for a in b[:-1]])
for v in np.unique(rec[:,0]):
    x=rec[rec[:,0]==v]; x=x[np.argsort(x[:,1])]
    for s in np.split(x,np.flatnonzero(np.diff(x[:,1])>30)+1):
        n=s[:,3]+s[:,4]; f=np.flatnonzero(s[:,3]>0)
        if len(f): bf.append(s[:f[0]+1,4].sum()); rg.append(s[f[0],2])
        # windows of 1 s: P(no hit | beams) under independence with q(range)
        w=((s[:,1]-s[0,1])//10).astype(int)
        for k in np.unique(w): y=s[w==k]; nn=y[:,3]+y[:,4]; pred.append(np.exp((nn*np.log1p(-qfun(y[:,2]))).sum())); obs.append(y[:,3].sum()==0); nb.append(nn.sum())
bf=np.array(bf);rg=np.array(rg);pred=np.array(pred);obs=np.array(obs);nb=np.array(nb)
print('approaches with a hit:',len(bf),' free votes collected before the first hit 25/50/75/90%:',np.percentile(bf,[25,50,75,90]).round(0),' share with >=5 / >=20 free votes first:',(bf>=5).mean().round(2),(bf>=20).mean().round(2),' range at first hit 25/50/75%:',np.percentile(rg,[25,50,75]).round(2))
print('1 s windows: P(no hit) predicted by independent beams vs observed, by number of crossing beams')
for lo,hi in ((1,3),(3,6),(6,12),(12,25),(25,50),(50,1000)):
    m=(nb>=lo)&(nb<hi); 
    if m.sum()>20: print(f'  beams {lo}-{hi-1}: windows {m.sum()}, predicted {pred[m].mean():.2f}, observed {obs[m].mean():.2f}')
