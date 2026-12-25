"""B2: a saved map refers to an aside map inside the autosave directory, which a later run cleans up."""
import shutil, sys, os, warnings
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
warnings.simplefilter("always")
packets, truth = room_run()
work = Path(HERE) / "b2"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
def tree(): return sorted(str(p.parent) for p in Path("maps").rglob("color.npz"))
m = feed(MapServer(cfg), packets[:100]); big = len(m.backend.keyframes)
for p in shifted(packets[60:], 2.0, make(rot("z", 0.4), [1.0, 2.0, 0.0]), 100.0): m.on_packet(p)       # odometry starts anew, not recognised yet
m.save("maps/live")                                               # autosave
s = MapServer.load(cfg, "maps/live")                              # the mapping process has crashed and starts again
for p in shifted(packets[60:], 2.0, make(rot("z", 0.4), [1.0, 2.0, 0.0]), 200.0): s.on_packet(p)
s.join(s.stored[0], np.eye(4))                                    # resume
s.save(Path("maps/office").resolve())                             # `save maps/office`
with np.load("maps/office/grid.npz") as g: print("maps/office refers to", [os.path.relpath(o) for o in g["others"].tolist()])
print("on disk:", tree())
n = MapServer(cfg)                                                # next day: run --autosave maps/live
for p in packets[:60]: n.on_packet(p)
n.save("maps/live")
print("after the first autosave of the next run:", tree())
o = MapServer.load(cfg, "maps/office")
print("maps/office now brings", len(o.stored), "map(s); keyframes that are gone:", big)
