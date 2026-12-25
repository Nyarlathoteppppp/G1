import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime import _core
from realtime.config.g1 import core_config
np.set_printoptions(precision=2,suppress=True,linewidth=200)
O='/tmp/claude-0/s/952302915169/scratchpad'
f,t0,t1,wk=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),int(sys.argv[4])
d=np.load(f'{O}/trk/{f}.npz'); off=np.concatenate([[0],np.cumsum(d['n'])]); c=core_config().local_map
c.track_accel=.3; c.track_noise=.07
for kv in sys.argv[5:]: k,v=kv.split('='); setattr(c,k,type(getattr(c,k))(float(v)))
L=_core.LocalMap(c); first=True
for i,t in enumerate(d['t']):
    xyz=d['xyz'][off[i]:off[i+1]]; foot=d['foot'][i]; o=d['origin'][i]
    if first: L.assume_free(foot[0],foot[1],1.0,foot[2]); first=False
    L.update(t,xyz,o,foot)
    if not t0<=t<=t1: continue
    w=d['walk'][i][wk]; p=w[:2]-w[2:]*(d['now'][i]-t)
    m=(np.linalg.norm(xyz[:,:2]-p,axis=1)<0.35)&(xyz[:,2]>foot[2]+.2)
    dyn=np.asarray(L.dynamic_index); md=np.zeros(len(xyz),bool); md[dyn]=True
    s=f"{t:6.2f} robot {o[:2]} walker {p} v {w[2:]} pts {m.sum()} dyn {(m&md).sum()} |"
    for k in L.tracks:
        if np.linalg.norm(k.position-p)<1.5: s+=f" T{k.id} {k.position} v {k.velocity} h{k.hits} a{t-k.t:.1f} sv {np.sqrt(np.trace(k.covariance[2:,2:])/2):.2f}"
    print(s)
