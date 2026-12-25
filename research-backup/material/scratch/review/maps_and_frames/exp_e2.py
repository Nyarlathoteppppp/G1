import shutil, sys, os, warnings
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
os.chdir(Path(HERE) / "e")
cfg = g1.core_config()
D1, D2 = make(rot("z", 1.1), [3.0, -7.0, 0.0]), make(rot("z", -0.7), [5.0, 4.0, 0.0])
s = MapServer.load(cfg, "office")
print("office keyframes", len(s.stored[0].backend.keyframes))
for p in shifted(packets[40:85], 2.0, D1, 100.0): s.on_packet(p)
print("R1 keyframes", len(s.backend.keyframes), "open parts", len(s.backend._parts))
for k, p in enumerate(shifted(packets[50:], 3.0, D2, 200.0)):
    s.on_packet(p)
    n = [(o.searches, o.refused) for o in s.stored]
    s.background(2000.0 + 0.5 * k)
    if k % 5 == 0 or [(o.searches, o.refused) for o in s.stored] != n:
        print(round(p.t, 1), [("O" if o.path else "R1", "searches", o.searches, "refused", o.refused, "conf", o.confirmed, "places", len(o.evidence), "share", round(o.share, 3), "common", [round(e[1].common, 1) for e in o.evidence]) for o in s.stored], s.joined)
