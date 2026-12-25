"""REAL public data (GrandTour 2024-11-11-16-14-23, ANYmal quadruped, inverted MID-360). NOT a G1.
Pilot: given a corridor that is obstacle-free in everything the LiDAR has seen up to t0, how often does LiDAR evidence arriving within tau
show an obstacle in that corridor?  = empirical 'newly appeared / newly seen obstacle' term of the validity certificate.
usage: python p1_hazard.py  (poses: scratchpad/lio_full.npz, LiDAR-inertial odometry of the main session)"""
import json, os, sys, numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl,T=z['t'],z['T']
meta=json.load(open(D+'points/.zarray')); cod=get_codec(meta['compressor']); CH=meta['chunks']
C=0.10; HW=0.40; L=3.0                                                      # cell, corridor half width, corridor length (m)
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); ok=np.abs(tl[j]-ts)<0.03
print('scans',len(ts),'with pose',ok.sum(),'z-axis check (mean world z of lidar x,y,z axes)',T[:,2,:3].mean(0).round(3))
keys=[None]*len(ts); K=1<<20
def pack(ij): return (ij[:,0]+K//2)*K+(ij[:,1]+K//2)
for c in range(int(np.ceil(len(ts)/CH[0]))):
    f=D+f'points/{c}.0.0'
    if not os.path.exists(f): continue
    A=np.frombuffer(cod.decode(open(f,'rb').read()),'<f4').reshape(CH)
    for i in range(c*CH[0],min((c+1)*CH[0],len(ts))):
        if not ok[i]: continue
        p=A[i-c*CH[0],:valid[i]].astype(np.float64); r=np.linalg.norm(p,axis=1); p=p[(r>0.9)&(r<12)]
        M=T[j[i]]; w=p@M[:3,:3].T+M[:3,3]; d=np.linalg.norm(w[:,:2]-M[:2,3],axis=1)
        near=d<3; g=np.percentile(w[near,2],5) if near.sum()>200 else np.nan   # crude local ground height
        if not np.isfinite(g): continue
        h=w[:,2]-g; o=w[(h>0.30)&(h<1.5)]                                        # obstacle band
        k,n=np.unique(pack(np.floor(o[:,:2]/C).astype(np.int64)),return_counts=True); keys[i]=k[n>=2]
# corridor templates: arcs from the robot, heading = direction of travel over the next/previous second
s=np.arange(0.5,L+1e-6,C/2); v=np.arange(-HW,HW+1e-6,C/2); kap=np.linspace(-0.6,0.6,13); arcs=[]
for a in kap:
    th=a*s; x=np.where(abs(a)<1e-6,s,np.sin(th)/(a if abs(a)>1e-6 else 1)); y=np.where(abs(a)<1e-6,0*s,(1-np.cos(th))/(a if abs(a)>1e-6 else 1))
    P=np.stack([x[:,None]-np.sin(th)[:,None]*v,y[:,None]+np.cos(th)[:,None]*v],-1).reshape(-1,2); arcs.append(P)
pos=np.array([T[jj][:3,3] for jj in j]); taus=[0.5,1,2,3,5]; hist=int(sys.argv[1]); res={t:[0,0] for t in taus}; nfree=0; ntot=0; per=[]
step=5
for i in range(max(60,hist),len(ts)-60,step):
    if keys[i] is None or not ok[i]: continue
    a,b=max(0,i-5),min(len(ts)-1,i+5); dv=pos[b,:2]-pos[a,:2]; sp=np.linalg.norm(dv)/(ts[b]-ts[a])
    if (sp<0.3)==(sys.argv[2]=='moving') or (sys.argv[2]=='still' and sp>0.05): continue
    psi=np.arctan2(dv[1],dv[0]); R=np.array([[np.cos(psi),-np.sin(psi)],[np.sin(psi),np.cos(psi)]])
    old=np.unique(np.concatenate([keys[q] for q in range(i-hist,i+1) if keys[q] is not None]))
    # dilate old by 0.3 m so that pose/deskew jitter of known obstacles is not counted as new
    ox,oy=old//K-K//2,old%K-K//2; dil=np.unique(np.concatenate([pack(np.c_[ox+dx,oy+dy]) for dx in range(-3,4) for dy in range(-3,4)]))
    free=[]
    for P in arcs:
        q=np.unique(pack(np.floor((P@R.T+pos[i,:2])/C).astype(np.int64))); ntot+=1
        if not np.isin(q,old).any(): free.append(q[~np.isin(q,dil)])
    nfree+=len(free)
    if not free: continue
    row=[ts[i],sp,len(free)]
    for t in taus:
        e=i+int(round(t*10)); new=[keys[q] for q in range(i+1,min(e+1,len(ts))) if keys[q] is not None]
        if not new: row.append(np.nan); continue
        u,n=np.unique(np.concatenate(new),return_counts=True); u=u[n>=2]; bad=sum(np.isin(q,u).any() for q in free)      # seen in >=2 scans
        res[t][0]+=bad; res[t][1]+=len(free); row.append(bad/len(free))
    per.append(row)
per=np.array(per); print('evaluated instants',len(per),'candidate arcs',ntot,'free at t0',nfree)
for n,t in enumerate(taus): print(f'tau {t}s  corridor invalidated by new evidence: {res[t][0]}/{res[t][1]} = {100*res[t][0]/max(1,res[t][1]):.1f}%   instants with any invalidation {100*np.nanmean(per[:,3+n]>0):.1f}%')
np.save('/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/hazard_rows_var.npy',per)
