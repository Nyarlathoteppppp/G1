"""Full simulation (MuJoCo, simulated scans, real tracker): somebody follows the robot at a fixed distance through the hall of `crossing`, nobody else is there.
full_follow.py KEEP SEED [END]"""
import sys, time, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
keep, seed, end = float(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else 60.0
class Follower:
    radius, height, reactive = 0.22, 1.70, False
    def __init__(self, keep):
        self.keep, self.p, self.v, self.old, self.speed = keep, np.array([-keep, 0.0]), np.zeros(2), None, 0.0
    def advance(self, dt, now, robot):
        robot = np.array(robot, float)[:2]
        if self.old is not None: self.speed += (np.linalg.norm(robot - self.old) / dt - self.speed) * dt / 0.5
        self.old = robot; d = robot - self.p; n = np.linalg.norm(d)
        want = d / n * np.clip(self.speed + (n - self.keep), 0.0, 1.2) if now > 3.0 else np.zeros(2)
        self.v = self.v + (want - self.v) * dt / 0.5; self.p = self.p + self.v * dt
    def position(self): return self.p
    def velocity(self, now): return self.v
w = SCENES["crossing"](); f = Follower(keep); w.walkers = [f] if keep > 0 else []
sim = ClosedLoop(w, RunConfig(seed, end, progress=False)); t0 = time.time(); log = []
real = sim.core.front.plan if hasattr(sim.core, "front") else None
def spy(now, *a, **k):
    out = real(now, *a, **k)
    if out is not None: log.append((now, *sim.robot.pose()[:3], *f.p, *out.command, out.mode.value, len([t for t in sim.core.front.snapshot.local.tracks if t.walks])))
    return out
if real: sim.core.front.plan = spy
r = sim.run()
print({k: r.get(k) for k in ("mode", "time_s", "path_m", "collisions", "fallen", "min_pedestrian_gap_m", "goal_distance_m")}, f"{time.time() - t0:.0f} s of computing")
last = -9
for x in log:
    if x[0] - last > 2.0: last = x[0]; print("t %5.1f robot %5.2f %5.2f yaw %5.2f | he %5.2f %5.2f dist %4.2f | cmd %5.2f %5.2f %5.2f %s, %d people" % (*x[:6], np.hypot(x[4] - x[1], x[5] - x[2]), *x[6:]))
