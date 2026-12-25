import sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
dom, iface = int(sys.argv[1]), sys.argv[2]; ChannelFactoryInitialize(dom, iface)
c = LocoClient(); c.SetTimeout(0.3); t = time.time(); c.Init(); print(f"Init took {time.time()-t:.2f} s")
t = time.perf_counter(); r = c.GetFsmId(); print("GetFsmId ->", r, f"{(time.perf_counter()-t)*1000:.1f} ms")
print("SetVelocity while damping ->", c.SetVelocity(0.3, 0, 0, 0.4)); print("SetFsmId(999) ->", c.SetFsmId(999)); print("SetFsmId(500) ->", c.SetFsmId(500))
T = []; codes = []
for i in range(100):
    t = time.perf_counter(); codes.append(c.SetVelocity(0.3, 0.0, 0.1, 0.4)); T.append((time.perf_counter() - t) * 1000); time.sleep(0.03)
T.sort(); print(f"SetVelocity x100: codes {set(codes)}, RTT ms p50/p95/max = {T[50]:.2f}/{T[95]:.2f}/{T[-1]:.2f}")
print("Move() returns:", c.Move(0.1, 0, 0)); print("StopMove() returns:", c.StopMove())
c.SetVelocity(0.3, 0, 0, 0.4); print("client goes silent now"); time.sleep(1.0)
fq = [v for v in vars(c._ClientBase__stub if hasattr(c, "_ClientBase__stub") else c).values() if "Future" in type(v).__name__]; print("pending futures obj:", [type(f).__name__ for f in fq])
