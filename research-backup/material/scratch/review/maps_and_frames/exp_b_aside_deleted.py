"""B: an aside map that was loaded with a relative path is deleted by a save to the absolute path of the same directory."""
import shutil, sys, os, warnings
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
warnings.simplefilter("always")
packets, truth = room_run()
print("packets", len(packets))
work = Path(HERE) / "b"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
os.chdir(work)
cfg = g1.core_config()

# Run 1: odometry starts anew in the middle; saved before the robot has been recognised in its first map.
m = feed(MapServer(cfg), packets[:60])
first = len(m.backend.keyframes), len(m.color)
later = shifted(packets[60:], 2.0, make(rot("z", 0.4), [1.0, 2.0, 0.0]), 100.0)
m.on_packet(later[0])                            # new session: the first map is put aside
for p in later[1:]:
    m.on_packet(p)                               # no background(), so nothing is recognised
print("run 1: stored", [(s.frame, s.path) for s in m.stored], "running keyframes", len(m.backend.keyframes))
m.save(Path("maps/office").resolve())            # `save maps/office`, app.request resolves the path
print("on disk after run 1:", sorted(str(p.relative_to(work)) for p in work.rglob("*.npz")))

# Run 2: run --map maps/office
m2 = MapServer.load(cfg, "maps/office")
print("run 2: loaded", [(str(s.path), len(s.backend.keyframes)) for s in m2.stored])
main = m2.stored[0]
for p in shifted(packets[60:], 3.0, np.eye(4), 200.0)[:20]:
    m2.on_packet(p)
m2.join(main, make(rot("z", 0.4), [1.0, 2.0, 0.0]))            # recognised in the main map; the pose is known here from the construction
print("after recognition: still waiting for", [str(s.path) for s in m2.stored])
m2.save(Path("maps/office").resolve())           # `save maps/office`
print("on disk after `save maps/office`:", sorted(str(p.relative_to(work)) for p in work.rglob("*.npz")))
with np.load("maps/office/grid.npz") as g:
    print("others written in the new map:", g["others"].tolist())
m3 = MapServer.load(cfg, "maps/office")
print("run 3 knows", len(m3.stored), "map(s); keyframes lost:", first[0], "voxels lost:", first[1])
