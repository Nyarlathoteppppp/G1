"""H: maps of a robot that has not moved yet (no keyframe) or has made one keyframe, stored and loaded again."""
import shutil, sys, os, traceback
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
work = Path(HERE) / "h"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
for name, n in (("standing", 18), ("one keyframe", None)):
    m = MapServer(cfg)
    for k, p in enumerate(packets):
        if n is not None and k >= n: break
        m.on_packet(p); m.background(p.t)
        if n is None and len(m.backend.keyframes) == 1: break
    m.save(name)
    print(f"{name}: scans {k}, keyframes {len(m.backend.keyframes)}, voxels {len(m.color)}")
    try:
        s = MapServer.load(cfg, name)
        print("   loaded; waiting for", len(s.stored), "map(s)")
        for k, p in enumerate(shifted(packets, 2.0, np.eye(4), 100.0)):
            s.on_packet(p)
            s.background(1000.0 + 0.2 * k)
            if s.joined:
                print("   recognised after", k, "scans"); break
        print("   localised:", s.joined, " searches", [o.searches for o in s.stored], "refused", [o.refused for o in s.stored])
        try:
            s.save(name)
            print("   can be saved to the same directory")
        except ValueError as e:
            print("   save:", str(e)[:120])
    except Exception as e:
        print("   " + "".join(traceback.format_exception(e)[-2:]).replace("\n", "\n   "))
