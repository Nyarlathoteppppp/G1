import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run(); r2, _ = cached("room_r2", None); cfg = g1.core_config()
A = feed(MapServer(cfg), packets); f = os.path.join(HERE, "xe_office"); A.save(f)
s = MapServer.load(cfg, f)
for p in r2[:30]: s.on_packet(p)
print("map_mb of the status", round(s.nbytes / 1e6, 1), "MB; stored map beside it", round(sum(o.color.bytes + o.backend.bytes() + o.grid.nbytes for o in s.stored) / 1e6, 1), "MB")
print("status with an infinite goal_sigma:", json.dumps({"goal_sigma": round(float("inf"), 3)}))
