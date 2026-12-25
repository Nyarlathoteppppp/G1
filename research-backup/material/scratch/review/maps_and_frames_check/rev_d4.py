"""D and E on the path of the program: run --map office --autosave live; the mapping process dies before the robot was recognised, and later."""
import shutil, sys, os, warnings
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "d4"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
def parts(b):
    comp = list(range(len(b.keyframes)))
    def find(i):
        while comp[i] != i: i = comp[i]
        return i
    for e in b.edges: comp[find(e[0])] = find(e[1])
    return len({find(i) for i in range(len(comp))})
def name(s, f): return "office" if f == office else "live (first minutes)"
m = feed(MapServer(cfg), packets); m.save("office"); office = m.frame
W_O = truth[round(packets[-1].t, 3)] @ inv(packets[-1].T_odom_imu) @ inv(m.backend.T_map_odom)
W_2 = truth2[round(r2[-1].t, 3)] @ inv(r2[-1].T_odom_imu)
goal = np.array([2.0, 0.5, 0.0])

print("== crash before the robot has been recognised in the office map")
s = MapServer.load(cfg, "office")
for p in r2[:75]: s.on_packet(p)                                   # no search yet
s.save("live"); left = Guidance.read(s.guidance(1.0).buffer()); young = s.frame
s = MapServer.load(cfg, "live")
print("restart loads", [str(o.path.name) for o in s.stored])
s.resume(left, 1.0)
print("after resume: frame", name(s, s.frame), ", still waiting for", [o.path.name for o in s.stored])
for k, p in enumerate(r2[75:]):
    s.on_packet(p); f = s.frame
    s.background(1000 + p.t)
    if s.frame != f:
        b = s.backend
        print(f"recognised in {name(s, s.frame)} at {p.t:.1f} s: pose graph in {parts(b)} pieces, uncertainty to the office keyframes {b.relative_sigma()[-7:].round(3)}, localised={s.joined}")
print("at the end: pieces", parts(s.backend), "keyframes", len(s.backend.keyframes))

print("== crash after the robot has been recognised in the office map, last autosave from before")
s = MapServer.load(cfg, "office")
for p in r2[:75]: s.on_packet(p)
s.save("live"); young = s.frame
for p in r2[75:]:
    s.on_packet(p); s.background(1000 + p.t)
    if s.joined: break
print("recognised in", name(s, s.frame), "at", round(p.t, 1), "s; goto is allowed:", s.joined)
g = s.planner.go_to(goal[:2]); left = Guidance.read(s.guidance(1.0).buffer())
s = MapServer.load(cfg, "live")
s.resume(left, 1.0)
print("restarted: frame", name(s, s.frame), ", waiting for", [o.path.name for o in s.stored], ", goto allowed:", s.joined)
s._turn = 0
for q in [q for q in r2 if q.t > p.t]:
    s.on_packet(q); f = s.frame; s.background(3000 + q.t)
    if s.frame != f: print(f"recognised in {name(s, s.frame)} at {q.t:.1f} s; goto allowed:", s.joined)
print("frame at the end:", name(s, s.frame), "; goto allowed:", s.joined, "; searches in live", [(o.searches, o.refused, len(o.evidence)) for o in s.stored])
if s.joined:
    s.planner.go_to(goal[:2])
    got, want = transform(W_2 @ inv(s.backend.T_map_odom), goal[None])[0, :2], transform(W_O, goal[None])[0, :2]
    print("a new `goto 2.0 0.5` (office coordinates) leads", round(float(np.linalg.norm(got - want)), 2), "m away from the place")
