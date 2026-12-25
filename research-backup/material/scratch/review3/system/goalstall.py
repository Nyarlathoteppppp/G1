"""Where does the robot stop in front of the goal, without any people? Straight approach in the empty hall, goal at different places relative to the cells."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
w, a = S["door_meet_7.0"](); a["max_time"] = 27.0
seen = {}
from realtime import _core
real = _core.plan_local
def spy(grid, pose, velocity, field, moving, ref, limit, dist, heading, config, age, *more):
    r = real(grid, pose, velocity, field, moving, ref, limit, dist, heading, config, age, *more)
    seen.update(args=(grid, np.array(pose), np.array(velocity), None if field is None else np.array(field), list(moving), ref, limit, dist, heading, config, age, *more), r=np.array(r.command)); return r
_core.plan_local = spy
done = set()
def hook(t, body, view, nav, out):
    for q in (21.0, 22.2, 23.4, 24.6, 26.2):
        if abs(t - q) < 0.05 and q not in done:
            done.add(q); A = list(seen["args"]); cfg = A[9]
            cfg.explain = True; r = real(*A); cfg.explain = False
            T = np.array(r.table); o = np.argsort(T[:, 3])
            print(f"t {q} pose {A[1].round(3)} v {A[2].round(2)} goal path end {np.array(nav.guidance.path)[-1].round(3)} chosen {np.array(r.command).round(2)}  creep {np.array(cfg.creep).round(3)}")
            print("      vx    vy    wz  score  goal  head  clear  miss")
            for i in list(o[:4]) + [int(np.argmin(np.abs(T[:, 0] - v) * 10 + np.abs(T[:, 1]) + np.abs(T[:, 2]))) for v in (0.0, 0.12, 0.2, 0.3, 0.5)]:
                print("   ", T[i, :3].round(2), T[i, 3:8].round(3))
r = run(w, hook=hook, **a); show("door_meet_7.0", r)
