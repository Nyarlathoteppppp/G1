import json, os, sys, numpy as np
from numcodecs import get_codec
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j)
rec=np.load('off3_moving_100.npy'); cache={}
def scan(i):
    c=i//CH[0]
    if c not in cache: cache.clear(); cache[c]=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
    return cache[c][i-c*CH[0],:valid[i]].astype(np.float64)
u,n=np.unique(rec[:,0].astype(int),return_counts=True); o=np.argsort(-n); pick=[]
for k in o:
    if all(abs(u[k]-q)>40 for q in pick): pick.append(int(u[k]))
    if len(pick)==8: break
fig,ax=plt.subplots(2,8,figsize=(36,9))
for c,i in enumerate(sorted(pick)):
    M=T[j[i]]; q=rec[rec[:,0]==i]; P=[]
    for ii in (i-1,i,i+1): p=scan(ii); p=p[np.linalg.norm(p,axis=1)>0.3]; Mi=T[j[ii]]; P.append(p@Mi[:3,:3].T+Mi[:3,3]-M[:3,3])
    w=np.concatenate(P); f=M[:2,0]/np.linalg.norm(M[:2,0]); xy=np.c_[w[:,:2]@f,w[:,:2]@np.array([-f[1],f[0]])]; h=w[:,2]+0.933
    m=(np.abs(xy)<4).all(1)&(h>0.12); ax[0,c].scatter(xy[m,0],xy[m,1],s=1.5,c=h[m],cmap='turbo',vmin=0,vmax=1.5); ax[0,c].plot(q[:,1],q[:,2],'rs',ms=7,mfc='none'); ax[0,c].set_title(f't={ts[i]-ts[0]:.1f}s'); ax[0,c].set_xlim(-4,4); ax[0,c].set_ylim(-4,4); ax[0,c].set_aspect('equal'); ax[0,c].grid(alpha=.3)
    d=np.min(np.hypot(xy[:,0,None]-q[:,1],xy[:,1,None]-q[:,2]),axis=1); near=(d<0.15); ax[1,c].hist(h[near],bins=np.arange(-0.1,1.6,0.05),color='r'); ax[1,c].set_yscale('log'); ax[1,c].grid(alpha=.3)
    b=near&(h>0.15); print(f't={ts[i]-ts[0]:.1f}s cells={len(q)} x {q[:,1].mean():.2f} y {q[:,2].mean():.2f} obstacle-band pts {b.sum()} height 10/50/90 {np.percentile(h[b],[10,50,90]).round(2)}')
plt.tight_layout(); plt.savefig('look3.png',dpi=45)
