"""REAL public data. Are the 0.55 m lines world-fixed (rope / rail / tape) or body-fixed (artefact)? Accumulate band points in world frame and in body frame, compare sharpness."""
import json, os, sys, numpy as np
from numcodecs import get_codec
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
W=[];Bf=[];tt=[]
for c in range(int(np.ceil(len(ts)/CH[0]))):
    A=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
    for i in range(c*CH[0],min((c+1)*CH[0],len(ts))):
        if not ok[i]: continue
        p=A[i-c*CH[0],:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); M=T[j[i]]; hz=p@M[2,:3]+0.933
        m=(r>0.6)&(np.hypot(p[:,0],p[:,1])<2.2)&(hz>0.48)&(hz<0.64); q=p[m]
        # keep only vertically isolated points: no other return within 0.12 m horizontally at height 0.12..0.42
        lo=p[(r>0.4)&(hz>0.12)&(hz<0.42)]
        if len(q)==0: continue
        if len(lo): d=np.min(np.hypot(q[:,0,None]-lo[:,0],q[:,1,None]-lo[:,1]),axis=1) if len(q)*len(lo)<4e7 else np.zeros(len(q)); q=q[d>0.12]
        if len(q)==0: continue
        W.append(q@M[:3,:3].T+M[:3,3]); Bf.append(q); tt.append(np.full(len(q),ts[i]-ts[0]))
W=np.concatenate(W);Bf=np.concatenate(Bf);tt=np.concatenate(tt); print('isolated band points',len(W))
def sharp(xy,c=0.05):
    k,n=np.unique(np.floor(xy/c).astype(int),axis=0,return_counts=True); return len(k),np.sort(n)[::-1][:max(1,len(k)//10)].sum()/n.sum()
for name,xy in (('world',W[:,:2]),('body',Bf[:,:2])): a,b=sharp(xy); print(f'{name}: occupied 5 cm cells {a}, share of points in the densest 10% cells {b:.2f}')
fig,ax=plt.subplots(1,2,figsize=(18,9)); ax[0].scatter(W[:,0],W[:,1],s=1,c=tt,cmap='turbo'); ax[0].plot(T[:,0,3],T[:,1,3],'k-',lw=.5); ax[0].set_aspect('equal'); ax[0].set_title('world frame, colour=time, black=robot path'); ax[1].scatter(Bf[:,0],Bf[:,1],s=1,c=tt,cmap='turbo'); ax[1].set_aspect('equal'); ax[1].set_title('lidar frame'); plt.tight_layout(); plt.savefig('world.png',dpi=55)
