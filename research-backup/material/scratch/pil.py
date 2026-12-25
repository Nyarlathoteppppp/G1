import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime import _core
from realtime.config.g1 import core_config
np.set_printoptions(precision=2,suppress=True,linewidth=200)
O='/tmp/claude-0/s/952302915169/scratchpad'
d=np.load(f'{O}/trk/s14.npz'); off=np.concatenate([[0],np.cumsum(d['n'])]); c=core_config().local_map
L=_core.LocalMap(c); first=True
for i,t in enumerate(d['t']):
    xyz=d['xyz'][off[i]:off[i+1]]; foot=d['foot'][i]; o=d['origin'][i]
    if first: L.assume_free(foot[0],foot[1],1.0,foot[2]); first=False
    L.update(t,xyz,o,foot)
    if 26.0<=t<=26.25:
        w=d['walk'][i][2]; p=w[:2]-w[2:]*(d['now'][i]-t); u=(p-o[:2])/np.linalg.norm(p-o[:2]); n=np.array([-u[1],u[0]])
        dy=xyz[np.asarray(L.dynamic_index)]; q=(dy[:,:2]-p); m=np.linalg.norm(q,axis=1)<1
        print(round(float(t),2),'dyn along',np.percentile(q[m]@u,[0,5,50,95,100]),'across',np.percentile(q[m]@n,[0,5,50,95,100]))
        a=(xyz[:,:2]-p); m=(np.linalg.norm(a,axis=1)<1)&(xyz[:,2]>foot[2]+.3)&(xyz[:,2]<foot[2]+1.7)
        h=np.histogram(a[m]@n,np.arange(-1,1.01,.1))[0]; print('   all across hist',h)
        h=np.histogram(q[np.linalg.norm(q,axis=1)<1]@n,np.arange(-1,1.01,.1))[0]; print('   dyn across hist',h)
