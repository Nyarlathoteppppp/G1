import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.tests import conftest
from realtime.tests.test_search import Task, CUP
from realtime.semantic_memory.coverage import surfaces
run=conftest.run.__wrapped__() if hasattr(conftest.run,'__wrapped__') else conftest.run.__pytest_wrapped__.obj()
k=Task(run,[("cup",CUP,3)])
k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
k.go(1.0); print(k.s.state, k.s.log)
k.go(.5,'failed'); print(k.s.state, k.s.log)
k.m.planner.exhausted=True; k.go(1.0); print(k.s.state,k.s.log)
s=k.m; st,es,o=k.s._snapshot(); m=s.things.looked.mask(st.shape,o); u=surfaces(st,o,s.grid.cell,m); a=surfaces(st,o,s.grid.cell)
print(len(u),len(a),len(s.things.looked), 'unseen around', np.unique(np.round(u/0.5)*.5,axis=0)[:40].tolist()); print(st.shape, s.grid.state.shape, o, s.grid.origin)
