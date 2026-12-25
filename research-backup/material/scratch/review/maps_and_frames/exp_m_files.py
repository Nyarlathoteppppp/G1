"""What happens to files over several runs: `_new`, references into the autosave directory, the same map loaded twice."""
import shutil, sys, os, warnings
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
work = Path(HERE) / "m"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
def final_save(m, save):                         # the lines of app.mapping
    try: m.save(save)
    except ValueError as e:
        beside = str(Path(save).resolve()) + "_new"
        m.save(beside)
        print(f"   {e}; the new map is in {os.path.relpath(beside)}")
def scans(n0, n1, session): return shifted(packets[n0:n1], session, np.eye(4), 100.0 * session)
def frame(p):
    with np.load(Path(p) / "grid.npz") as g: return str(g["frame"])[:6], int(g["keyframes"])
m = feed(MapServer(cfg), packets); m.save("maps/office")
print("-- M1: the same command on two days, robot not recognised on either")
for day, (a, b) in ((1, (20, 140)), (2, (90, 125))):
    s = MapServer.load(cfg, "maps/office")
    for p in scans(a, b, 1.0 + day): s.on_packet(p)
    final_save(s, "maps/office"); print(f"   day {day}: maps/office_new = (frame, keyframes)", frame("maps/office_new"))
print("-- M2: --map maps/office_new --save maps/office, not recognised")
s = MapServer.load(cfg, "maps/office_new")
for p in scans(20, 60, 5.0): s.on_packet(p)
try: final_save(s, "maps/office")
except Exception as e: print("   the final save fails:", type(e).__name__, str(e)[:110], "-> nothing is stored")
print("-- diamond: --map maps/office_new --save maps/office_new, not recognised, then --map of the result")
s = MapServer.load(cfg, "maps/office_new")
for p in scans(20, 60, 6.0): s.on_packet(p)
final_save(s, "maps/office_new")
s = MapServer.load(cfg, "maps/office_new_new")
print("   loaded:", [(os.path.relpath(o.path), o.frame[:6]) for o in s.stored])
for p in scans(20, 60, 7.0): s.on_packet(p)
twice = [o for o in s.stored if o.path.name == "office"]
if len(twice) > 1:
    before = len(s.backend.keyframes)
    s.join(twice[0], np.eye(4)); print("   recognised in office; waiting for", [os.path.relpath(o.path) for o in s.stored], "; keyframes", len(s.backend.keyframes))
    try: s.save("maps/office"); print("   saved")
    except ValueError as e: print("   save maps/office:", str(e)[:120])
    s.join(twice[1], np.eye(4)); print("   recognised in office once more; keyframes", len(s.backend.keyframes))
