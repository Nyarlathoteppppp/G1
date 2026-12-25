"""E and C along the documented daily command: run --map office --autosave live; one crash of the mapping process; `save office`."""
import shutil, sys, os, resource
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
resource.setrlimit(resource.RLIMIT_AS, (3 << 30, 3 << 30))          # the endless loading below must not hurt anybody else
packets, truth = room_run(); r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "e6"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
m = feed(MapServer(cfg), packets); m.save("office"); office = m.frame
first = m.backend.keyframes[0].T_map_imu[:2, 3].copy(); cloud0 = m.backend.keyframes[0].cloud
def others(p):
    with np.load(Path(p) / "grid.npz") as g: return [os.path.relpath(o) for o in g["others"].tolist()]
def until_crash():
    s = MapServer.load(cfg, "office")
    for p in r2[:75]: s.on_packet(p)
    s.save("live")                                                   # autosave, robot not recognised yet
    for p in r2[75:]:
        s.on_packet(p); s.background(1000 + 10 * p.t)
        if s.joined: break
    left = Guidance.read(s.guidance(1.0).buffer())
    print("  recognised in the office:", s.frame == office, "; localised", s.joined)
    s = MapServer.load(cfg, "live"); s.resume(left, 1.0)             # crash and restart
    print("  mapping process restarted from the autosave: office frame", s.frame == office, "; localised", s.joined)
    return s, [q for q in r2 if q.t > p.t]
print("A. `save office` before the robot has been recognised in the autosave")
s, rest = until_crash()
for q in rest[:3]: s.on_packet(q)
s.save("office")
print("  office refers to", others("office"), ", live refers to", others("live"))
t = time.time()
try: MapServer.load(cfg, "office"); print("  next day --map office: loads")
except BaseException as e: print(f"  next day --map office: {type(e).__name__} after {time.time() - t:.0f} s with a limit of 3 GB")
shutil.rmtree("office"); shutil.rmtree("live"); m.save("office")
print("B. `save office` after the robot has been recognised in the autosave, too")
s, rest = until_crash()
for k, q in enumerate(rest):
    s.on_packet(q); s.background(3000 + 10 * q.t)
    if s.joined: break
print("  recognised in the autosave: office frame", s.frame == office, "; localised", s.joined)
if s.joined:
    s.save("office")
    t = MapServer.load(cfg, "office").stored[0]
    k = next(k for k in t.backend.keyframes if len(k.cloud) == len(cloud0) and np.array_equal(k.cloud, cloud0))
    print("  first place of the office map: stored at", first.round(2), "before, at", k.T_map_imu[:2, 3].round(2), "after `save office`; frame name kept:", t.frame == office)
