"""Corrected reader for GrandTour missions (REAL public data, ANYmal quadruped, inverted MID-360; NOT a G1).
T_world_lidar = T_world_imu (project LIO output) @ T_imu_lidar (dataset calibration); points deskewed per point time. Earlier scripts wrongly used T_world_imu as the LiDAR pose."""
import json, os, sys, numpy as np
from numcodecs import get_codec
S='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/'; sys.path[:0]=[S+'exp',S+'corecopy']
from load import zarr1
MISS={'HAUS-1':'2024-11-11-16-14-23','ETH-2':'2024-10-01-11-47-44','ICE-1':'2024-11-02-21-12-51','CON-2':'2024-12-09-09-41-46','ARC-6':'2024-11-18-17-13-09','HEAP-1':'2024-11-14-13-45-37'}
def rotvec(R):
    w=np.arccos(np.clip((np.trace(R,axis1=1,axis2=2)-1)/2,-1,1)); v=np.stack([R[:,2,1]-R[:,1,2],R[:,0,2]-R[:,2,0],R[:,1,0]-R[:,0,1]],1); return v*np.where(w<1e-7,0.5,w/np.maximum(2*np.sin(w),1e-12))[:,None]
def rod(v,p):
    th=np.linalg.norm(v,axis=1,keepdims=True); k=v/np.maximum(th,1e-12); c=np.cos(th); s=np.sin(th); return p*c+np.cross(k,p)*s+k*(np.sum(k*p,1,keepdims=True))*(1-c)
class Mission:
    def __init__(s,name,extrinsic=True):
        from realtime.sensors.grandtour import GrandTourMission
        d=MISS[name]; f=S+f'exp/lio2_{name}.npz'; s.name=name; s.D=S+f'missions/{d}/x/livox_points/livox_points/'; E=GrandTourMission(S+'missions/'+d).T_imu_lidar if extrinsic else np.eye(4)
        z=np.load(f); s.tl,s.T=z['t'],z['T']@E; s.ts=zarr1(s.D+'timestamp'); s.valid=zarr1(s.D+'valid')[:,0].astype(int)
        s.mp=json.load(open(s.D+'points/.zarray')); s.cp=get_codec(s.mp['compressor']); s.mt=json.load(open(s.D+'time/.zarray')); s.ct=get_codec(s.mt['compressor'])
        s.RV=rotvec(np.einsum('nji,njk->nik',s.T[:-1,:3,:3],s.T[1:,:3,:3])); s.P=s.Q=None; s.a=s.b=-1
    def index(s,i):
        k=min(max(np.searchsorted(s.tl,s.ts[i]),1),len(s.tl)-1); return k-1 if abs(s.tl[k-1]-s.ts[i])<abs(s.tl[k]-s.ts[i]) else k
    def scans(s,step=1,rmin=0.7,rmax=12.0,origins=False):
        n0=s.mp['chunks'][0]; n1=s.mt['chunks'][0]
        for i in range(0,len(s.ts),step):
            k=s.index(i)
            if abs(s.tl[k]-s.ts[i])>0.03: continue
            if i//n0!=s.a: s.a=i//n0; s.P=np.frombuffer(s.cp.decode(open(s.D+f'points/{s.a}.0.0','rb').read()),s.mp['dtype']).reshape(s.mp['chunks'])
            if i//n1!=s.b: s.b=i//n1; s.Q=np.frombuffer(s.ct.decode(open(s.D+f'time/{s.b}.0','rb').read()),s.mt['dtype']).reshape(s.mt['chunks'])
            p=s.P[i-s.a*n0,:s.valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); m=(r>rmin)&(r<rmax); p=p[m]; t=s.Q[i-s.b*n1,:s.valid[i]][m]*1e-9
            q=np.clip(np.searchsorted(s.tl,t)-1,0,len(s.tl)-2); f=np.clip((t-s.tl[q])/(s.tl[q+1]-s.tl[q]),-0.5,1.5)[:,None]; o=s.T[q,:3,3]+(s.T[q+1,:3,3]-s.T[q,:3,3])*f
            w=np.einsum('nij,nj->ni',s.T[q,:3,:3],rod(s.RV[q]*f,p))+o; yield (i,s.T[k],w,o) if origins else (i,s.T[k],w)          # world points, true ray origins
if __name__=='__main__':
    import collections
    for ex in (False,True):
        M=Mission('HAUS-1',ex); cells=collections.Counter(); n=0; g=[]
        for i,T,w in M.scans(step=7,rmax=5.0):
            h=w[:,2]-T[2,3]; d=np.linalg.norm(w[:,:2]-T[:2,3],axis=1); lo=h[(d>1.2)&(d<2.5)]; g.append(np.percentile(lo,20)) if len(lo)>50 else None
            s=(h>-0.6)&(h<0.3); n+=s.sum(); cells.update(map(tuple,np.unique(np.floor(w[s]/0.04).astype(int),axis=0)))
        print('extrinsic',ex,'points',n,'occupied 4 cm voxels (fewer = sharper)',len(cells),' sensor height above ground (m)',round(-float(np.median(g)),3))
