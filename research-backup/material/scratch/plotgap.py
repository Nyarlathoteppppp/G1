import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from realtime.geometry import transform, inv
from realtime.simulation.world import SCENES
d=np.load('/tmp/claude-0/s/952302915169/scratchpad/dbg_start.npz'); T=d['T']; p=d['pose']
s=d['state']; e=d['esdf']; o=d['origin']; c=float(d['cell'])
ys,xs=np.mgrid[0:s.shape[0],0:s.shape[1]]
P=np.stack([o[0]+(xs+.5)*c,o[1]+(ys+.5)*c,0*xs],-1).reshape(-1,3)
Q=transform(T@np.eye(4),P)[:,:2]
f,ax=plt.subplots(figsize=(9,7))
m=(abs(Q[:,0]-p[0])<2)&(abs(Q[:,1]-p[1])<1.6)
col=np.array([[.6,.6,.6],[1,1,1],[.85,.1,.1],[.2,.2,.9],[.9,.6,.1]])
ax.scatter(Q[m,0],Q[m,1],c=col[np.clip(s.reshape(-1)[m],0,4)],s=30,marker='s')
path=transform(T@inv(d['Tmo']),np.column_stack([d['path'],np.zeros(len(d['path']))]))[:,:2] if len(d['path']) else np.zeros((0,2))
ax.plot(path[:,0],path[:,1],'g.-')
w=SCENES['office']()
for i in w.items:
    if i.shape=='box' and i.center[2]+i.size[2]/2>0.05:
        x0,y0=i.center[0]-i.size[0]/2,i.center[1]-i.size[1]/2; ax.add_patch(plt.Rectangle((x0,y0),i.size[0],i.size[1],fill=False,ec='k'))
cs,sn=np.cos(p[2]),np.sin(p[2])
for x,y,r in ((.23,.08,.165),(.23,-.08,.165),(.02,.06,.19),(.02,-.06,.19),(-.1,0,.21)):
    ax.add_patch(plt.Circle((p[0]+cs*x-sn*y,p[1]+sn*x+cs*y),r,fill=False,ec='m'))
ax.set_xlim(p[0]-1.8,p[0]+1.8); ax.set_ylim(p[1]-1.4,p[1]+1.4); ax.set_aspect('equal'); f.savefig('/tmp/claude-0/s/952302915169/scratchpad/gap.png',dpi=80)
