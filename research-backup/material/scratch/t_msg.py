import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, time
from realtime import _core
from realtime.runtime.core import RealtimeCore
from realtime.runtime.messages import *
c=RealtimeCore(); print('core ok', c.status())
rng=np.random.default_rng(0)
v=LocalView(1.0,rng.integers(0,3,(256,256)).astype(np.uint8),rng.normal(size=(256,256)).astype(np.float32),None,np.array([1.,2.]),c.cfg.local_map,[])
p=ScanPacket(1.0,5.0,3,np.eye(4),rng.normal(size=(20,14)),rng.normal(size=(20000,3)).astype(np.float32),np.arange(5,dtype=np.int32),np.zeros((0,3),np.int32),0.1,True,-1.2,v)
t=time.perf_counter(); 
for _ in range(50): b=p.buffer()
t1=time.perf_counter()
for _ in range(50): q=ScanPacket.read(b)
t2=time.perf_counter(); print('pack ms',(t1-t)*20,'unpack ms',(t2-t1)*20,'bytes',len(b))
assert (q.points==p.points).all() and (q.local.state==v.state).all() and q.trusted is True and q.cleared.shape==(0,3) and q.local.config.cell==0.05
g=Guidance(2.0,np.eye(4),Goal(3,np.array([1.,2.]),None,'红色灭火器'),np.zeros((4,2)),False,5.0,True,1.0); h=Guidance.read(g.buffer()); print(h.goal,h.path.shape,h.t)
g=Guidance(2.0,np.eye(4)); h=Guidance.read(g.buffer()); assert h.goal is None and h.path is None
r=Report(1.0,2,'goto',1,0,np.array([.1,.2,.3]),.19,'x','active',['a'],np.zeros((5,3))); s=Report.read(r.buffer()); print(s)
