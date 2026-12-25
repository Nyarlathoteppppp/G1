"""C: two stored maps that name each other are loaded for ever. Uses the file names the program itself chooses (`<save>_new`)."""
import shutil, sys, os, warnings, traceback, resource
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
work = Path(HERE) / "c"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
os.chdir(work)
cfg = g1.core_config()

def final_save(m, save):                         # the lines of app.mapping
    try:
        m.save(save)
    except ValueError as e:
        beside = str(Path(save).resolve()) + "_new"
        m.save(beside)
        print("  ", e, "; the new map is in", os.path.relpath(beside))

def others(p):
    with np.load(Path(p) / "grid.npz") as g:
        return [os.path.relpath(o) for o in g["others"].tolist()]

m = feed(MapServer(cfg), packets)
m.save("maps/office")
print("day 0: maps/office others", others("maps/office"))
# day 1: run --map maps/office --save maps/office, robot is not recognised (another part of the building)
m = MapServer.load(cfg, "maps/office")
for p in shifted(packets[:70], 2.0, np.eye(4), 100.0): m.on_packet(p)
final_save(m, "maps/office")
print("day 1: maps/office_new others", others("maps/office_new"))
# day 2: run --map maps/office_new --save maps/office, robot comes to the office first, is recognised there
m = MapServer.load(cfg, "maps/office_new")
print("day 2: loaded", [str(s.path) for s in m.stored])
for p in shifted(packets[70:], 3.0, np.eye(4), 200.0): m.on_packet(p)
m.join(m.stored[1], np.eye(4))
final_save(m, "maps/office")
print("day 2: maps/office others", others("maps/office"), " maps/office_new others", others("maps/office_new"))
# day 3: run --map maps/office
n = [0]
load = type(m.backend).load.__func__
import realtime.runtime.stored as stored
keep = stored.MapBackend.load
def counted(path, config=None):
    n[0] += 1
    return keep(path, config)
stored.MapBackend.load = staticmethod(counted)
resource.setrlimit(resource.RLIMIT_AS, (6 << 30, 6 << 30))
t = time.time()
try:
    MapServer.load(cfg, "maps/office")
    print("day 3: loaded")
except BaseException as e:
    print(f"day 3: {type(e).__name__}: {str(e)[:120]} after {n[0]} loads, {time.time() - t:.0f} s, peak {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6:.1f} GB")
