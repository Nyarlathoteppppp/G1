import sys; sys.path[:0]=['/tmp/claude-0/s/952302915169/scratchpad/audit-lidar','/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/h2']
from harness import *; import surfel2
rng=np.random.default_rng(0); o=surfel().Map(0.18); m=surfel2.Map(0.18)
X=np.concatenate([np.c_[rng.uniform(-6,6,(60000,2)),rng.normal(0,.01,60000)],np.c_[rng.uniform(-6,6,30000),rng.normal(1.2,.01,30000),rng.uniform(0,2.7,30000)]]); o.add(X); m.add(X)
q=X[rng.choice(len(X),2600)]+rng.normal(0,.01,(2600,3))+[.03,.02,-.02]
d,a,b,c,H=o.solve(q,np.eye(3),np.zeros(3),.25,.047,.8); HH,bb,a2,b2,c2,_=m.linearize(q,np.eye(3),np.zeros(3),.25,.047)
D=np.diag([16+1e-8]*3+[.8+1e-8]*3); print('delta orig',d); print('delta from linearize',np.linalg.solve(HH+D,bb),a==a2,b==b2); print('sizeof Cell',surfel2.sizeof_cell,'Bucket',surfel2.sizeof_bucket)
