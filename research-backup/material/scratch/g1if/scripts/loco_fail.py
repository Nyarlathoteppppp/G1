import sys, time, threading
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.rpc import request_future
ChannelFactoryInitialize(0, "lo"); mode = sys.argv[1]; to = float(sys.argv[2])
Q = []; o = request_future.RequestFutureQueue.__init__
def init(self): o(self); Q.append(self)
request_future.RequestFutureQueue.__init__ = init
c = LocoClient(); c.SetTimeout(to); c.Init(); R = []
for i in range(int(sys.argv[3])):
    t = time.perf_counter(); r = c.SetVelocity(0.1, 0, 0, 0.4); R.append((r, round(time.perf_counter() - t, 3)))
d = [v for v in vars(Q[0]).values() if isinstance(v, dict)]
print(f"[{mode}] timeout={to}: first calls {R[:3]} last {R[-1]}; codes {sorted({r for r, _ in R})}; futures still stored: {len(d[0]) if d else '?'} of {len(R)}")
