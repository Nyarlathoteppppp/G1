"""Two runs that are never recognised and are saved over the map they were started with: what is left of it."""
import sys, os, shutil, warnings
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
packets, truth = room_run(); r2, _ = cached("room_r2", None); cfg = g1.core_config()
w = Path(HERE, "x8b"); shutil.rmtree(w, ignore_errors=True); w.mkdir(); os.chdir(w); warnings.simplefilter("ignore")
show = lambda p: [(os.path.relpath(o.path), len(o.backend.keyframes), len(o.color)) for o in MapServer.load(cfg, p).stored]
o = feed(MapServer(cfg), packets); o.save("maps/office"); print("office:", show("maps/office"))
for k, part in enumerate((packets[:50], packets[60:110])):
    m = MapServer.load(cfg, "maps/office"); m._next_search = np.inf                 # not recognised in this run
    for p in part: m.on_packet(p)
    m.backend.close_keyframe(part[-1].t, 0.0) if False else None
    try: m.save("maps/office"); print(f"run {k + 1} saved, then:", show("maps/office"))
    except ValueError as e: print(f"run {k + 1}: {str(e)[:110]}")
