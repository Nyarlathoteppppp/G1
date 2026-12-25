"""1c: the operator puts `<dir>_new` in the place of the old map. And: an autosave of a run without any scan replaces yesterday's autosave."""
import sys, os, shutil, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
import realtime.runtime.stored as stored
from realtime.runtime import contract
from realtime.runtime.processes import Mapping
packets, truth = room_run(); r2, _ = cached("room_r2", None)
work = Path(HERE) / "x12"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config(); PRE = f"rvchk{os.getpid()}_"
class Enough(Exception): pass
n = [0]; keep = stored.MapBackend.load
def counted(path, config=None):
    n[0] += 1
    if n[0] > 30: raise Enough
    return keep(path, config)
stored.MapBackend.load = staticmethod(counted)
m = MapServer(cfg)
for p in packets: m.on_packet(p)
m.save("maps/office")
s = MapServer.load(cfg, "maps/office")
for p in shifted(r2, 2.0, np.eye(4), 100.0): s.on_packet(p)
try: s.save("maps/office")
except ValueError: s.save(str(Path("maps/office").resolve()) + "_new")
shutil.rmtree("maps/office"); Path("maps/office_new").rename("maps/office")            # `rm -r maps/office; mv maps/office_new maps/office`
n[0] = 0
try: MapServer.load(cfg, "maps/office"); print("1c: loads")
except Enough: print("1c: after `mv maps/office_new maps/office` the map names itself: stopped by the test after 30 loads")
stored.MapBackend.load = staticmethod(keep)
m.save("live"); print("yesterday's autosave:", len(MapServer.load(cfg, "live").stored[0].backend.keyframes), "keyframes")
try:
    q = Mapping(cfg, prefix=PRE, autosave="live", autosave_period=0.3)
    end = time.monotonic() + 2.0
    while time.monotonic() < end: q.step(); time.sleep(0.01)
    q.close()
    b = MapServer.load(cfg, "live").stored[0]
    print(f"today, no sensor connected, one autosave period later: {len(b.backend.keyframes)} keyframes, {len(b.color)} voxels")
finally:
    for f in Path("/dev/shm").glob(PRE + "*"): f.unlink()
