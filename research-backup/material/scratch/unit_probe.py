import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from types import SimpleNamespace as N
from realtime.runtime.core import RealtimeCore, CoreConfig
c=RealtimeCore(CoreConfig()); xyz=np.random.rand(5000,3).astype(np.float32); true=np.linspace(0,.1,5000)
for name,k in (('correct',1.),('field in us read as ns',1e-3),('field in s read as ns',1e-9),('field in ns read as us',1e3)):
    rel=(true*k).astype(np.float32); print(name,'| t_end from points:',c.front.scan_problem(N(t0=0.,t_end=float(rel.max()),xyz=xyz,rel_time=rel)),'| fixed t_end 0.1:',c.front.scan_problem(N(t0=0.,t_end=.1,xyz=xyz,rel_time=rel)))
