"""The operator walks behind the robot and keeps his distance: he never comes closer than that. follow.py [p_turn w_trapped]"""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
class Follower:
    """Walks towards the robot with the speed that keeps `keep` metres (pelvis to centre), never backwards, follows its speed within half a second."""
    radius = 0.22
    def __init__(self, keep, side=0.0, tau=0.5):
        self.keep, self.p, self.v, self.side, self.tau = keep, np.array([-keep, side]), np.zeros(2), side, tau
    def advance(self, dt, now, robot):
        d = np.asarray(robot) - self.p + [0.0, self.side]; n = np.linalg.norm(d)
        want = d / n * np.clip(0.5 + 1.0 * (n - self.keep), 0.0, 1.2) if n > self.keep - 0.5 else np.zeros(2)
        self.v = self.v + (want - self.v) * dt / self.tau; self.p = self.p + self.v * dt
    def position(self): return self.p
hall = L.Hall((-6.0, -8.0, 16.0, 8.0)); args = sys.argv[1:]
def conf():
    c = L.NavigatorConfig()
    for a in args:
        k, v = a.split("="); setattr(c.local, k, float(v))
    return c
for name, people in (("nobody", []), *((f"follower keeps {k} m, {s} m aside", [Follower(k, s)]) for k, s in ((1.2, 0.0), (1.5, 0.0), (2.0, 0.0), (2.5, 0.0), (3.0, 0.0), (1.5, 0.7), (2.0, 1.0)))):
    r = L.go(hall, people, (0.0, 0.0, 0.0), (10.0, 0.0), max_time=80.0, config=conf)
    v = np.linalg.norm(np.diff(r["q"][:, :2], axis=0), axis=1) / 0.1
    side = np.abs(r["cmd"][:, 1])
    print(f"{name:34s} {r['mode']:8s} took {r['took']:5.1f} s path {r['path_m']:5.1f} m stood {r['stood']:4.1f} s aside {r['aside']:4.2f} m gap {r['gap_m']:5.2f} sideways>0.15 {(side > 0.15).mean() * 100:3.0f} % backwards {(r['cmd'][:, 0] < -0.05).mean() * 100:3.0f} %", flush=True)
