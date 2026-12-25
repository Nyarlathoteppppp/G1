"""Somebody follows the robot: always walks towards it with the robot's own speed plus (distance - keep) per second, 0.5 s lag, never closer than keep at the start."""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
class Follower:
    radius = 0.22
    def __init__(self, keep, start=(0.0, 0.0)):
        self.keep, self.p, self.v, self.old, self.speed = keep, np.array(start, float) - [keep, 0.0], np.zeros(2), None, 0.0
    def advance(self, dt, now, robot):
        robot = np.array(robot, float)
        if self.old is not None: self.speed += (np.linalg.norm(robot - self.old) / dt - self.speed) * dt / 0.5
        self.old = robot; d = robot - self.p; n = np.linalg.norm(d)
        want = d / n * np.clip(self.speed + (n - self.keep), 0.0, 1.2)
        self.v = self.v + (want - self.v) * dt / 0.5; self.p = self.p + self.v * dt
    def position(self): return self.p
if __name__ == "__main__":
    hall = L.Hall((-6.0, -8.0, 16.0, 8.0))
    keeps = [float(k) for k in sys.argv[1].split(",")]; seeds = int(sys.argv[2])
    def conf():
        c = L.NavigatorConfig()
        for a in sys.argv[3:]:
            k, v = a.split("="); setattr(c.local, k, float(v))
        return c
    for keep in keeps:
        for seed in range(seeds):
            r = L.go(hall, [Follower(keep)], (0.0, 0.0, 0.0), (10.0, 0.0), max_time=50.0, config=conf, seed=seed)
            dist = np.array([np.linalg.norm(x["people"][0][0] - x["q"][:2]) for x in r["trace"]])
            print(f"keeps {keep} m seed {seed}: {r['mode']:8s} took {r['took']:5.1f} s path {r['path_m']:5.1f} m aside {r['aside']:4.2f} m, to the goal {np.linalg.norm(r['q'][-1,:2] - [10, 0]):4.1f} m, centre distance {dist.min():4.2f}..{dist.max():4.2f}, gap {r['gap_m']:5.2f}, sideways {(np.abs(r['cmd'][:, 1]) > 0.15).mean() * 100:3.0f} % of the time", flush=True)
