"""Real tracker in simulated scans: somebody turns round within T seconds (speed falls linearly, 1 -> -1). What does Gaits remember?"""
import sys, numpy as np
import realtime.tests.test_people as P
from realtime.navigation.navigator import Gaits

class Turner:
    radius, height = 0.22, 1.70
    def __init__(self, a, b, speed, start, T):
        self.a, self.b, self.speed, self.start, self.T = np.array(a, float), np.array(b, float), speed, start, T
        self.L = np.linalg.norm(self.b - self.a); self.u = (self.b - self.a) / self.L; self.t = 0.0
    def at(self, t):
        t = t - self.start
        if t <= 0: return 0.0, 0.0
        tt = self.L / self.speed
        if t < tt: return self.speed * t, self.speed
        s = t - tt
        if s < self.T: return self.L + self.speed * (s - s * s / self.T), self.speed * (1 - 2 * s / self.T)
        return self.L + self.speed * (self.T - s), -self.speed
    def advance(self, dt, now, robot): self.t = now
    def position(self): return self.a + self.u * self.at(self.t)[0]
    def velocity(self, t): return self.u * self.at(t)[1]

for speed in (0.8, 1.0, 1.2):
    for T in (1.0, 1.5, 2.0, 2.5):
        for route in (((2.5, -2.5), (2.5, 1.0)), ((1.2, -2.5), (1.2, 1.3))):
            w = Turner(*route, speed, 1.0, T); g = Gaits(); rows = []
            tt = 1.0 + w.L / speed
            for t, local, p, v in P.watch(P.hall(w), tt + T + 0.6, seed=1):
                tr = [k for k in local.tracks if k.walks or (k.hits >= 2 and np.linalg.norm(k.velocity) > 0.21)]
                q = dict(zip([k.id for k in tr], g.update(tr)))
                k = P.nearest(local, p[0])
                if k is None or k.id not in q: rows.append((t - tt, v[0][1], np.nan, np.nan, np.nan)); continue
                gait, vel = q[k.id], np.array(k.velocity)
                done = 0.5 - 0.5 * np.clip(vel @ gait / (gait @ gait), -1, 1) if np.linalg.norm(gait) > 0.3 else 0.0
                rows.append((t - tt, v[0][1], vel[1], gait[1], (0.05 + 0.95 * done) if np.linalg.norm(gait) > 0.3 else 0.0))
            r = np.array(rows)
            half = r[(r[:, 0] > 0.0) & (r[:, 0] < T)]
            # remembered gait at the moment the true speed is about zero
            i = np.nanargmin(np.abs(r[:, 0] - 0.5 * T)); j = np.nanargmin(np.abs(r[:, 0] - 0.75 * T))
            print(f"speed {speed} turn {T} x {route[0][0]}: at zero speed: tracker {r[i,2]:5.2f} gait {r[i,3]:5.2f} p(turn) {r[i,4]:4.2f} | at -v/2: tracker {r[j,2]:5.2f} gait {r[j,3]:5.2f} p(turn) {r[j,4]:4.2f}", flush=True)
            if "-v" in sys.argv and route[0][0] == 2.5:
                for x in half[::1]: print("    %5.2f true %5.2f seen %5.2f gait %5.2f p %4.2f" % tuple(x))
