"""Shared reader: GrandTour MID-360 scans with per-point deskewing by interpolating LIO poses (public real data)."""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int); z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
mp=json.load(open(D+'points/.zarray')); cp=get_codec(mp['compressor']); mt=json.load(open(D+'time/.zarray')); ct=get_codec(mt['compressor'])
def rotvec(R):
    w=np.arccos(np.clip((np.trace(R,axis1=1,axis2=2)-1)/2,-1,1)); v=np.stack([R[:,2,1]-R[:,1,2],R[:,0,2]-R[:,2,0],R[:,1,0]-R[:,0,1]],1); return v*np.where(w<1e-7,0.5,w/np.maximum(2*np.sin(w),1e-12))[:,None]
def rod(v,p):
    th=np.linalg.norm(v,axis=1,keepdims=True); k=v/np.maximum(th,1e-12); c=np.cos(th); s=np.sin(th); return p*c+np.cross(k,p)*s+k*(np.sum(k*p,1,keepdims=True))*(1-c)
RV=rotvec(np.einsum('nji,njk->nik',T[:-1,:3,:3],T[1:,:3,:3]))
def scans(mode='deskew',shift=0.0,step=1,rmin=0.7,rmax=12.0):
    """yield i, T_world_lidar at scan stamp, points in that frame (deskewed), or raw points"""
    n0=mp['chunks'][0]; n1=mt['chunks'][0]; P=Q=None; a=b=-1
    for i in range(0,len(ts),step):
        k=np.searchsorted(tl,ts[i]); k=min(max(k,1),len(tl)-1); k=k-1 if abs(tl[k-1]-ts[i])<abs(tl[k]-ts[i]) else k
        if abs(tl[k]-ts[i])>0.03: continue
        if i//n0!=a: a=i//n0; P=np.frombuffer(cp.decode(open(D+f'points/{a}.0.0','rb').read()),'<f4').reshape(mp['chunks'])
        p=P[i-a*n0,:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); s=(r>rmin)&(r<rmax); p=p[s]
        if mode=='deskew':
            if i//n1!=b: b=i//n1; Q=np.frombuffer(ct.decode(open(D+f'time/{b}.0','rb').read()),'<f8').reshape(mt['chunks'])
            t=Q[i-b*n1,:valid[i]][s]*1e-9+shift; m=np.clip(np.searchsorted(tl,t)-1,0,len(tl)-2); f=np.clip((t-tl[m])/(tl[m+1]-tl[m]),-0.5,1.5)[:,None]
            q=rod(RV[m]*f,p); w=np.einsum('nij,nj->ni',T[m,:3,:3],q)+T[m,:3,3]+(T[m+1,:3,3]-T[m,:3,3])*f; p=(w-T[k,:3,3])@T[k,:3,:3]
        yield i,T[k],p
if __name__=='__main__':
    import collections
    k=1000; print('ts - first point time (ms):',(ts[k]-np.frombuffer(ct.decode(open(D+f'time/{k//mt["chunks"][0]}.0','rb').read()),'<f8').reshape(mt['chunks'])[k%mt['chunks'][0],0]*1e-9)*1e3)
    for name,kw in (('raw',dict(mode='raw')),('deskew shift 0',dict()),('deskew shift -0.1',dict(shift=-0.1)),('deskew shift +0.1',dict(shift=0.1))):
        cells=collections.Counter(); n=0
        for i,M,p in scans(step=7,rmax=5.0,**kw):
            h=p@M[2,:3]+0.933; s=(h>0.35)&(h<1.2); w=p[s]@M[:3,:3].T+M[:3,3]; u,c=np.unique(np.floor(w/0.04).astype(int),axis=0,return_counts=True); n+=s.sum(); cells.update(map(tuple,u))
        print(name,'points',n,'occupied 4 cm voxels (fewer = sharper)',len(cells))
