"""REAL public data (GrandTour 2024-11-11-16-14-23). Check: are the 'new obstacle' hits the robot's own body / close-range hits?
1) sensor-frame horizontal range histogram of obstacle-band points; 2) fraction of scans in which each body-frame cell is hit (self body = always hit)."""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
N=80; H=np.zeros((N,N)); Hb=np.zeros((N,N)); n=0; rh=[]
for c in range(int(np.ceil(len(ts)/CH[0]))):
    A=np.frombuffer(cod.decode(open(D+f'points/{c}.0.0','rb').read()),'<f4').reshape(CH)
    for i in range(c*CH[0],min((c+1)*CH[0],len(ts)),5):
        if not ok[i]: continue
        p=A[i-c*CH[0],:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); q=p[(r>0.9)&(r<4)]
        M=T[j[i]]; wz=q@M[2,:3]                     # height relative to lidar (world z)
        hb=q[(wz>-0.63)&(wz<0.57)]                  # obstacle band 0.30..1.5 m above ground (lidar at 0.93 m)
        ix=np.floor(hb[:,:2]/0.1).astype(int)+N//2; m=((ix>=0)&(ix<N)).all(1); g=np.zeros((N,N)); np.add.at(g,(ix[m,0],ix[m,1]),1); Hb+=(g>=2); n+=1
        rh.append(np.histogram(np.linalg.norm(hb[:,:2],axis=1),bins=np.arange(0.5,4.01,0.25))[0])
P=Hb/n; print('scans used',n); print('obstacle-band points per scan by horizontal range bin (0.5..4 m step .25):',np.mean(rh,axis=0).round(0).astype(int).tolist())
ii=np.argwhere(P>0.25); print('body-frame cells hit in >25% of scans (self body or attached operator):',len(ii)); 
if len(ii): xy=(ii-N//2+0.5)*0.1; o=np.argsort(np.hypot(*xy.T)); print('  x range',xy[:,0].min().round(2),xy[:,0].max().round(2),' y range',xy[:,1].min().round(2),xy[:,1].max().round(2),' horizontal range',np.hypot(*xy.T).min().round(2),np.hypot(*xy.T).max().round(2)); print('  examples (x,y,frac):',[(round(xy[k,0],2),round(xy[k,1],2),round(P[tuple(ii[k])],2)) for k in o[:12]])
for th in (0.10,0.15,0.25,0.5): 
    jj=np.argwhere(P>th); xy=(jj-N//2+0.5)*0.1; rr=np.hypot(*xy.T) if len(jj) else np.zeros(1); print('  cells >%.2f of scans: %d, max horizontal range %.2f'%(th,len(jj),rr.max()))
# motion direction in lidar frame: which lidar axis is 'forward'?
pos=T[:,:3,3]; dv=np.diff(pos[::10],axis=0); R=T[::10][:-1,:3,:3]; vb=np.einsum('nji,nj->ni',R,dv); sp=np.linalg.norm(dv[:,:2],axis=1); print('mean travel direction in lidar frame (moving):',(vb[sp>0.3]/sp[sp>0.3,None]).mean(0).round(2))
np.save('selfmap.npy',P)
