import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from scipy import ndimage
from realtime.runtime.map_server import MapServer
from realtime.config import g1
from realtime.geometry import inv, transform, make, rot
from realtime.mapping.backend import _level
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'
q=np.load(O+'queries.npz'); at=np.concatenate([[0],np.cumsum(q['n'])]); R=np.load(O+'try.npy')
out=[]
for m in sorted(set(R[:,0].astype(int))):
    s=MapServer.load(g1.core_config(),O+f'map{m}'); b=s.backend; b.start_session(); state,esdf,origin=s.grid.snapshot(); cell=s.grid.cell
    for r in R[(R[:,0]==m)&(R[:,3]>0)]:
        i=int(r[1]); T=q['T'][i]; c=q['cloud'][at[i]:at[i+1]]
        D=make(rot('z',0.7*i),[3.*np.sin(i),2.*np.cos(i),0.0])
        P=b.relocalize(c,D@T).T_map_imu
        p=transform(P,c); g=b._ground_height(transform(_level(D@T),c))+P[2,3]
        h=p[:,2]-g; u=p[(h>0.35)&(h<2.2)]
        k=np.floor((u[:,:2]-origin)/cell).astype(int); ok=(k>=0).all(1)&(k[:,0]<state.shape[1])&(k[:,1]<state.shape[0])
        k=k[ok]; occ=np.zeros(state.shape,int); np.add.at(occ,(k[:,1],k[:,0]),1)
        row=[m,i,r[2],r[6]<0.3 and r[7]<0.1]
        for margin in (0.15,0.25,0.35):
            bad=(occ>=2)&(state==1)&(esdf>margin)
            lab,n=ndimage.label(ndimage.binary_dilation(bad,iterations=2),np.ones((3,3)))
            e=0.0; area=0
            for j in range(1,n+1):
                y,x=np.nonzero(bad&(lab==j))
                if len(x)>=3: e=max(e,cell*np.hypot(np.ptp(x),np.ptp(y))); 
            row+=[e,bad.sum()*cell]
        # what the scan and the map have in common: seen structure inside the known area
        near=(occ>=2)&(state>0); agree=(occ>=2)&(state>=1)&(esdf<0.2)
        row+=[agree.sum()*cell, near.sum()*cell]
        out.append(row)
A=np.array(out,float); np.save(O+'ext.npy',A); g=A[:,3]>0
for name,k in (('extent, margin .15',4),('extent, margin .25',6),('extent, margin .35',8),('length .15',5),('length .25',7),('length .35',9),('agreeing length',10)):
    v=A[:,k]; print(f"{name:20s} right: p50 {np.median(v[g]):.2f} p95 {np.percentile(v[g],95):.2f} max {v[g].max():.2f}   wrong: min {v[~g].min():.2f} p5 {np.percentile(v[~g],5):.2f} p50 {np.median(v[~g]):.2f} max {v[~g].max():.2f}")
