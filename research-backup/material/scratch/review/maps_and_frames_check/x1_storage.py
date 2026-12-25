"""Findings 1, 2, 8 (and parts of 6): only the public calls of MapServer, in the order in which the documented commands make them."""
import sys, os, shutil, warnings, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
import realtime.runtime.stored as stored
warnings.simplefilter("always")
packets, truth = room_run()
r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "x1"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
class Enough(Exception): pass
n = [0, 10 ** 9]; seen = []
keep = stored.MapBackend.load
def counted(path, config=None):
    n[0] += 1; seen.append(os.path.relpath(path))
    if n[0] > n[1]: raise Enough
    return keep(path, config)
stored.MapBackend.load = staticmethod(counted)
def others(p):
    with np.load(Path(p) / "grid.npz") as g: return [os.path.relpath(o) if os.path.isabs(o) else o for o in g["others"].tolist()]
def load(p, limit=40):
    n[0], n[1] = 0, limit; seen.clear()
    try:
        m = MapServer.load(cfg, p)
        print(f"   load({p}): {[os.path.relpath(s.path) for s in m.stored]}")
        return m
    except Enough:
        print(f"   load({p}): STOPPED by the test after {limit} loads: {seen[:6]} ...")
def L(p):
    n[0], n[1] = 0, 40; seen.clear()
    return MapServer.load(cfg, p)
def until_joined(s, ps, t0=1000):
    for p in ps:
        s.on_packet(p); s.background(t0 + p.t)
        if s.joined: return p.t
def ABS(p): return str(Path(p).resolve())

m = feed(MapServer(cfg), packets); m.save("maps/office"); office = m.frame

print("== 1a: `run --map maps/office --autosave maps/live`, first autosave before the recognition, crash after it, `save maps/office`")
s = L("maps/office")
for p in r2[:75]: s.on_packet(p)
s.save("maps/live"); print("   live others:", others("maps/live"))
at = until_joined(s, r2[75:]); print("   recognised in office at", round(at, 1), s.frame == office)
left = Guidance.read(s.guidance(1.0).buffer())
s = load("maps/live"); s.resume(left, 1.0); print("   after the restart: in office:", s.frame == office, "; still waiting for", [str(o.path) for o in s.stored])
s.save(ABS("maps/office"))                                            # what `app save maps/office` sends
print("   save maps/office accepted; others", others("maps/office"), "| live others", others("maps/live"))
load("maps/office")

print("== 1b: a diamond without a cycle: live -> office, then a run from live that is saved elsewhere before it is recognised")
shutil.rmtree("maps"); m.save("maps/office")
s = L("maps/office")
for p in r2[:75]: s.on_packet(p)
s.save("maps/live")
s = load("maps/live")
for p in shifted(packets, 5.0, np.eye(4), 500.0)[:60]: s.on_packet(p)
s.save("maps/new"); print("   new others", others("maps/new"))
s = load("maps/new")
for o in [o for o in list(s.stored) if Path(o.path).name == "office"][:1]: s.join(o, np.eye(4))
print("   joined with office; still waiting for", [str(o.path) for o in s.stored])
for o in [o for o in list(s.stored) if Path(o.path).name != "office"]: s.join(o, np.eye(4))
try: s.save("maps/office"); print("   save maps/office accepted")
except ValueError as e: print("   save maps/office:", str(e).replace(str(work) + "/", ""))

print("== 2a: day 1: dropout, map put aside, saved before the recognition; day 2: relative --map, absolute save")
shutil.rmtree("maps")
s = feed(MapServer(cfg), packets); big = len(s.backend.keyframes)
s.new_session()
for p in shifted(r2, 2.0, np.eye(4), 100.0)[:75]: s.on_packet(p)
s.save(ABS("maps/office"))
print("   others", others("maps/office"), "| directories", sorted(x.name for x in Path("maps/office").glob("aside_*")), f"| keyframes of the aside: {big}, of the map itself {len(s.backend.keyframes)}")
s = load("maps/office")
small = next(o for o in s.stored if o.path == Path("maps/office"))
for p in shifted(r2, 3.0, np.eye(4), 200.0)[:75]: s.on_packet(p)
s.join(small, np.eye(4))                                              # recognised in the small map only
print("   waiting for", [str(o.path) for o in s.stored])
with warnings.catch_warnings(record=True) as w:
    s.save(ABS("maps/office"))
print("   saved; others", others("maps/office"), "| directories", sorted(x.name for x in Path("maps/office").glob("aside_*")))
load("maps/office")
print("   control: the same with an absolute --map")
shutil.rmtree("maps")
s = feed(MapServer(cfg), packets); s.new_session()
for p in shifted(r2, 2.0, np.eye(4), 100.0)[:75]: s.on_packet(p)
s.save(ABS("maps/office")); s = L(ABS("maps/office"))
small = next(o for o in s.stored if o.path == Path(ABS("maps/office")))
for p in shifted(r2, 3.0, np.eye(4), 200.0)[:75]: s.on_packet(p)
s.join(small, np.eye(4)); s.save(ABS("maps/office"))
print("   directories", sorted(x.name for x in Path("maps/office").glob("aside_*")))

print("== 2b: the aside belongs to maps/live and is only referred to by maps/office")
shutil.rmtree("maps")
s = feed(MapServer(cfg), packets); s.new_session()
for p in shifted(r2, 2.0, np.eye(4), 100.0)[:75]: s.on_packet(p)
s.save("maps/live"); left = Guidance.read(s.guidance(1.0).buffer())
s = load("maps/live"); s.resume(left, 1.0)
print("   after a restart from the autosave waiting for", [str(o.path) for o in s.stored])
s.save(ABS("maps/office")); print("   office others", others("maps/office"))
s = load("maps/office")
for p in shifted(r2, 4.0, np.eye(4), 300.0)[:75]: s.on_packet(p)
s.save("maps/live")                                                   # first autosave of the next day (live is not in the way: not loaded)
print("   directories in live", sorted(x.name for x in Path("maps/live").glob("aside_*")))
load("maps/office")

print("== 8: two runs that are never recognised, `--map maps/office --save maps/office`")
shutil.rmtree("maps"); m.save("maps/office")
def final_save(m, save):                                              # the lines of app.mapping
    try: m.save(save)
    except ValueError as e:
        beside = str(Path(save).resolve()) + "_new"
        m.save(beside); print("   refused; the new map is in", os.path.relpath(beside), "with", len(m.backend.keyframes), "keyframes, frame", m.frame)
s = L("maps/office")
for p in shifted(r2, 2.0, np.eye(4), 100.0): s.on_packet(p)
final_save(s, "maps/office")
s = L("maps/office")
for p in shifted(packets, 3.0, np.eye(4), 200.0)[:60]: s.on_packet(p)
final_save(s, "maps/office")
s = L("maps/office_new"); print("   maps/office_new now holds a map with", len(s.stored[0].backend.keyframes), "keyframes, frame", s.stored[0].frame)
for p in shifted(packets, 4.0, np.eye(4), 300.0)[:60]: s.on_packet(p)
try: final_save(s, "maps/office")
except ValueError as e: print("   third run with --map maps/office_new --save maps/office:", type(e).__name__, "- nothing is saved:", str(e).replace(str(work) + "/", ""))
