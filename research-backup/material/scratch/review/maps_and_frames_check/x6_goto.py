"""Finding 6 through the real class of the mapping process, fed over the real ring by a stand-in for the control process."""
import sys, os, shutil, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
from realtime.runtime import contract
from realtime.runtime.messages import Report
from realtime.runtime.processes import Mapping
packets, truth = room_run()
r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "x6"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config(); PRE = f"rvchk{os.getpid()}_"
ring, report = contract.ring(contract.ODOM, True, PRE), contract.slot(contract.REPORT, True, prefix=PRE)
report.write(Report(0.0).buffer())
def ask(m, **q):
    out = []; keep = m.inbox.reply; m.inbox.reply = lambda _, a: out.append(a); m._request(q); m.inbox.reply = keep; return out[0]
def push(m, ps, wait=0.0):
    for p in ps:
        ring.write(p.buffer())
        while m.step(): pass
        if wait: time.sleep(wait)
try:
    office = feed(MapServer(cfg), packets); office.save("office")
    print("== 1: --map office --autosave live, crash after the recognition, restart from the autosave of before")
    s = MapServer.load(cfg, "office")
    for p in r2[:75]: s.on_packet(p)
    s.save("live")
    for p in r2[75:]:
        s.on_packet(p); s.background(1000 + p.t)
        if s.joined: break
    at = p.t; slot = contract.slot(contract.GUIDANCE, True, prefix=PRE); slot.write(s.guidance(1.0).buffer()); slot._created = False
    m = Mapping(cfg, prefix=PRE, stored="live", autosave="live", autosave_period=0.5)
    before = os.stat("live/color.npz").st_mtime
    push(m, [q for q in r2 if q.t > at], 0.03)
    print("   frame is office:", m.map.frame == office.frame, "| waiting for", [str(o.path) for o in m.map.stored], "| goto 2 0.5 ->", ask(m, do="goto", x=2.0, y=0.5), "| autosave possible:", m._may_overwrite(),
          "| written again:", os.stat("live/color.npz").st_mtime > before)
    print("   save live ->", str(ask(m, do="save", path=str(Path("live").resolve())))[:150].replace(str(work) + "/", ""))
    m.close()
    print("== 2: the robot stands still when the autosave is written (no keyframe yet), next run --map live")
    m = Mapping(cfg, prefix=PRE, autosave="live0", autosave_period=0.2)
    push(m, [q for q in shifted(packets, 11.0, np.eye(4), 100.0)[:17]], 0.05)
    if m._saving: m._saving.join()
    print("   scans", m.map.scan_count, "keyframes", len(m.map.backend.keyframes), "autosave written:", Path("live0/color.npz").exists()); m.close()
    m = Mapping(cfg, prefix=PRE, stored="live0", autosave="live0", autosave_period=1.0)
    for q in shifted(packets, 12.0, np.eye(4), 200.0):
        ring.write(q.buffer())
        while m.step(): pass
        m._next_background = 0.0; m.map._next_search = -np.inf
    o = m.map.stored
    print("   after the whole walk: localised", m.map.joined, "| searches", [x.searches for x in o], "| keyframes of the stored map", [len(x.backend.keyframes) for x in o], "| goto ->", ask(m, do="goto", x=2.0, y=0.5),
          "| autosave possible:", m._may_overwrite())
    print("   save live0 ->", str(ask(m, do="save", path=str(Path("live0").resolve())))[:150].replace(str(work) + "/", ""))
    m.close()
    print("== 3: --map office, robot has not been recognised yet (doc 246: coordinates are understood in the current frame)")
    m = Mapping(cfg, prefix=PRE, stored="office"); push(m, shifted(r2, 13.0, np.eye(4), 300.0)[:10])
    print("   goto ->", ask(m, do="goto", x=2.0, y=0.5)); m.close()
finally:
    ring.close(); report.close()
    for f in Path("/dev/shm").glob(PRE + "*"): f.unlink()
