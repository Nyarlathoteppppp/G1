"""An aside in maps/live that only maps/office refers to; the next run does not load maps/office but writes its autosave to maps/live."""
import sys, os, shutil, warnings
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
packets, truth = room_run(); r2, _ = cached("room_r2", None); cfg = g1.core_config()
w = Path(HERE, "x2c"); shutil.rmtree(w, ignore_errors=True); w.mkdir(); os.chdir(w); warnings.simplefilter("ignore")
rel = lambda p: os.path.relpath(p) 
s = feed(MapServer(cfg), packets); s.new_session()
for p in shifted(r2, 2.0, np.eye(4), 100.0)[:75]: s.on_packet(p)
s.save("maps/live"); left = Guidance.read(s.guidance(1.0).buffer())
s = MapServer.load(cfg, "maps/live"); s.resume(left, 1.0)
s.save(str(w / "maps/office"))
print("office loads", [(rel(o.path), len(o.backend.keyframes)) for o in MapServer.load(cfg, "maps/office").stored])
n = feed(MapServer(cfg), packets[:60]); n.save("maps/live")                 # a run without --map, `--autosave maps/live`
print("after an autosave of a run without --map: office loads", [(rel(o.path), len(o.backend.keyframes)) for o in MapServer.load(cfg, "maps/office").stored], "| asides in live", len(list(Path("maps/live").glob("aside_*"))))
