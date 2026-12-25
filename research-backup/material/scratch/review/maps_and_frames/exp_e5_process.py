"""E in the class of the process: after one crash of the mapping process behind the recognition, with the autosave from before it."""
import shutil, sys, os
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from realtime.runtime.processes import Mapping
from realtime.runtime import contract
from realtime.runtime.channels import SharedLatest
packets, truth = room_run()
r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "e5"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config(); PRE = f"rvmf{os.getpid()}_"
m = feed(MapServer(cfg), packets); m.save("office"); office = m.frame
# first process: --map office --autosave live
s = MapServer.load(cfg, "office")
for p in r2[:75]: s.on_packet(p)
s.save("live")                                    # the autosave of minute one
for p in r2[75:]:
    s.on_packet(p); s.background(1000 + p.t)
    if s.joined: break
t = p.t
slot = contract.slot(contract.GUIDANCE, True, prefix=PRE)
s.planner.go_to((6.0, 0.5)); s.background(5000.0); slot.write(s.guidance(1.0).buffer())     # its last words
# second process
answers = []
q = Mapping(cfg, prefix=PRE, stored="live", autosave="live")
q.inbox.reply = lambda _, a: answers.append(a)
rest = [x for x in r2 if x.t > t]
q._first_packet(rest[0]); q.map.on_packet(rest[0])
q._request({"do": "goto", "x": 2.0, "y": 0.5}); q._request({"do": "status"})
print("frame is the office's:", q.map.frame == office, "; goal taken over:", q.map.planner.goal)
print("goto 2.0 0.5 ->", answers[0]); print("status localised:", answers[1]["localised"], "; autosave possible:", q._may_overwrite())
q.close(); slot.close()
