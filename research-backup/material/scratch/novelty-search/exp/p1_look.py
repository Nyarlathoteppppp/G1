"""REAL public data (GrandTour 2024-11-11-16-14-23). Draw raw points around the largest invalidation events (top view + side view)."""
import json, os, sys, numpy as np
from numcodecs import get_codec
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j)
rec=np.load('offenders.npy'); th=rec[:,0]+rec[:,1]; cache={}
def scan(i):
    c=i//CH[0]
    if c not in cache: cache.clear(); cache[c]=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
    p=cache[c][i-c*CH[0],:valid[i]].astype(np.float64); return p[np.linalg.norm(p,axis=1)>0.3]
u,n=np.unique(np.round(th,1),return_counts=True); order=np.argsort(-n); pick=[]
for k in order:
    if all(abs(u[k]-q)>8 for q in pick): pick.append(u[k])
    if len(pick)==4: break
fig,ax=plt.subplots(2,4,figsize=(20,10))
for c,t in enumerate(sorted(pick)):
    i=int(np.argmin(np.abs(ts-t))); p=scan(i); M=T[j[i]]; w=p@M[:3,:3].T; yaw=np.arctan2(M[1,0],M[0,0]); R=np.array([[np.cos(yaw),np.sin(yaw)],[-np.sin(yaw),np.cos(yaw)]]); xy=w[:,:2]@R.T; h=w[:,2]+0.933
    r3=np.linalg.norm(p,axis=1); m=(np.abs(xy)<4).all(1)&(h>0.12); ax[0,c].scatter(xy[m,0],xy[m,1],s=2,c=h[m],cmap='turbo',vmin=0,vmax=1.5); mm=m&(r3<=0.9); ax[0,c].scatter(xy[mm,0],xy[mm,1],s=3,c='k')
    q=rec[np.abs(th-ts[i])<0.06]; ax[0,c].plot(q[:,2],q[:,3],'rs',ms=9,mfc='none'); ax[0,c].set_title(f't={ts[i]-ts[0]:.1f}s top view (x fwd); red=offending; black r<0.9'); ax[0,c].set_xlim(-4,4); ax[0,c].set_ylim(-4,4); ax[0,c].set_aspect('equal'); ax[0,c].grid(alpha=.3)
    s=(np.abs(xy)<4).all(1); ax[1,c].scatter(np.hypot(*xy[s].T)*np.sign(xy[s,0]),h[s],s=1,c='0.5'); 
    if len(q): d=np.min(np.hypot(xy[:,0,None]-q[:,2],xy[:,1,None]-q[:,3]),axis=1); near=d<0.15; ax[1,c].scatter((np.hypot(*xy.T)*np.sign(xy[:,0]))[near],h[near],s=6,c='r'); print(f't={ts[i]-ts[0]:.1f}s n_off={len(q)} heights in 15cm neighbourhood 5/50/95%:',np.percentile(h[near],[5,50,95]).round(2),'n',near.sum())
    ax[1,c].set_ylim(-0.3,2); ax[1,c].set_xlim(-4,4); ax[1,c].grid(alpha=.3)
plt.tight_layout(); plt.savefig('look.png',dpi=60)
