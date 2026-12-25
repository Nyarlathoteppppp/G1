"""Finding 0, own test through MapServer only: two stored maps of the same room in different frames, recognised one after the other.
A: the operator's map (--map). B: another stored map (an autosave or a map put aside)."""
import sys, os, shutil
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
packets, truth = room_run()
r2, truth2 = cached("room_r2", None)
r1, truth1 = cached("room_r1", None)
work = Path(HERE) / "x0"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
A = feed(MapServer(cfg), packets); A.save("office"); office = A.frame
print("office:", len(A.backend.keyframes), "keyframes, frame", office)
W_O = truth[round(packets[-1].t, 3)] @ inv(packets[-1].T_odom_imu) @ inv(A.backend.T_map_odom)     # office frame -> world
# documented daily command: --map maps/office --autosave maps/live. First autosave before recognition, i.e. all packets, no `background`
s = MapServer.load(cfg, "office")
for p in r2[:75]:
    s.on_packet(p)
s.save("live")
print("live before recognition: own frame", s.frame, "stored refs", (Path("live") / "map.json").exists(), len(s.backend.keyframes), "keyframes")
# goes on and is recognised in office
at = None
for p in r2[75:]:
    s.on_packet(p); s.background(1000 + p.t)
    if s.joined:
        at = p.t; break
print("recognised in the office map at", at, "frame is office:", s.frame == office, "goto accepted:", s.joined)
s.planner.go_to([2.0, 0.5])
left = Guidance.read(s.guidance(1.0).buffer())
W_2 = truth2[round(r2[-1].t, 3)] @ inv(r2[-1].T_odom_imu)
def err(s, xy=(2.0, 0.5)):
    g = np.array([[*xy, 0.0]])
    return round(float(np.linalg.norm((transform(W_2 @ inv(s.backend.T_map_odom), g) - transform(W_O, g))[0, :2])), 3)
print("goal error before the crash:", err(s), "m")
# mapping process restarts with the autosave
for turn in (0, 1):
    t = MapServer.load(cfg, "live")
    t.resume(left, 1.0)
    print(f"\nrestart (turn {turn}): frame is office: {t.frame == office}; waiting for {[str(o.path) for o in t.stored]}; goto accepted: {t.joined}; goal error {err(t)} m")
    t._turn = turn
    for q in [q for q in r2 if q.t > at]:
        t.on_packet(q); f = t.frame; t.background(3000 + q.t)
        if t.frame != f:
            print(f"  at {q.t:.1f} s: the frame CHANGES; is office: {t.frame == office}; goto accepted: {t.joined}; running goal kept: {t.planner.goal is not None}")
            old = None if t.planner.goal is None else np.asarray(t.planner.goal.position)
            break
    print("  frame at the end is office:", t.frame == office, "; `goto 2.0 0.5` accepted:", t.joined, "; leads", err(t), "m away")
    if t.joined:
        t.save(f"office{turn}")
        import json
        u = MapServer.load(cfg, f"office{turn}")
        print("  saved: frame of the file is office:", u.stored[0].frame == office, "first office keyframe was at", A.backend.keyframes[0].T_map_imu[:2, 3].round(2),
              "now", min((k.T_map_imu for k in u.stored[0].backend.keyframes), key=lambda T: np.linalg.norm((W_2 @ inv(t.backend.T_map_odom) @ T)[:2, 3] - (W_O @ A.backend.keyframes[0].T_map_imu)[:2, 3]))[:2, 3].round(2))
