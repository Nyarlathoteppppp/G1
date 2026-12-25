"""Are back-to-back RPC requests lost?  usage: burst.py srv|cli ..."""
import sys, time, json, os
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco import g1_loco_api as A
ChannelFactoryInitialize(1, "lo")
if sys.argv[1] == "srv":
    from unitree_sdk2py.rpc.server import Server
    got = []
    class S(Server):
        def __init__(self): super().__init__(A.LOCO_SERVICE_NAME)
        def Init(self): self._SetApiVersion(A.LOCO_API_VERSION); self._RegistHandler(A.ROBOT_API_ID_LOCO_SET_VELOCITY, self.f, False)
        def f(self, p): got.append(json.loads(p)["velocity"][0]); return 0, ""
    s = S(); s.Init(); s.Start(False); t = time.time(); rows = {}
    while time.time() - t < float(sys.argv[2]): time.sleep(.05)
    for v in got: rows.setdefault(int(v) // 1000, []).append(int(v) % 1000)
    for k, r in sorted(rows.items()): print(f"  batch {k}: received {len(r)}/200, last index {r[-1]}, in order {r == sorted(r)}")
else:
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    c = LocoClient(); c.SetTimeout(1.0); c.Init(); time.sleep(1.5); c.SetVelocity(0, 0, 0)
    for b, gap in ((1, 0.), (2, .001), (3, .005), (4, .05)):
        for i in range(200): c._CallNoReply(A.ROBOT_API_ID_LOCO_SET_VELOCITY, json.dumps({"velocity": [b * 1000 + i, 0, 0], "duration": .4})); (time.sleep(gap) if gap else None)
        time.sleep(.5)
    print("  gaps: batch1 none, batch2 1 ms, batch3 5 ms, batch4 50 ms")
sys.stdout.flush(); os._exit(0)
