"""G2: full stack with the stand-in detector process, armed, idle. `find`, one second later `cancel`. Does the robot get moving commands afterwards?"""
import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
import stack
from realtime.simulation import world
stack.room = world.office
s = stack.Stack("review_motion_g2_", "--camera", "forward", "--camera-size", "320", "240", "--detector", "color")
try:
    s.until("mapping", {"do": "status"}); s.until("control", {"do": "arm"}); time.sleep(1.5)
    print("before:", s.ask("control", {"do": "status"})["safety"], "last command", [float(v) for v in s.trace[-1][2:]])
    f = s.ask("mapping", {"do": "find", "phrase": "extinguisher"}); time.sleep(1.0)
    c = s.ask("mapping", {"do": "cancel"}); t = s.now(); print("find ->", f, " cancel, 1 s later ->", c, flush=True)
    time.sleep(14.0)
    m = [q for q in s.trace if q[0] > t and q[1] == "active" and max(abs(v) for v in q[2:]) > 0.05]
    print(f"14 s after the cancel: {len(m)} non-zero active commands, the first {m[0][0] - t:.1f} s after the answer, e.g. {[float(v) for v in m[len(m) // 2][2:]]}" if m else "no motion after the cancel")
    q = s.ask("mapping", {"do": "status"})["search"]; print("search:", q["state"], q["log"]); g = s.guidance(); print("goal", g.goal, "route points", 0 if g.path is None else len(g.path))
finally: s.close()
