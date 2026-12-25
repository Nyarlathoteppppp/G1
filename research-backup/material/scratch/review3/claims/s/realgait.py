"""Simulated scans through the real tracker: somebody walks across at 1 m/s and turns round within T seconds. What does the navigator remember of his walk?"""
import sys, numpy as np
import realtime.tests.test_people as T
from realtime.benchmarks import encounters as E
from realtime.navigation.navigator import Gaits
from realtime.simulation.world import Walker
class Turner(Walker):
    turn_at = 5.0; turn = 2.0
    def advance(self, dt, now, robot):
        if now < self.start: return
        E.TURN = self.turn; self.now = now
        self.s = self.speed * (min(now, self.turn_at) - self.start) + self.speed * E.turned(now - self.turn_at)[0]
    def velocity(self, now):
        if now < self.start: return np.zeros(2)
        E.TURN = self.turn; return np.array([0.0, self.speed * E.turned(now - self.turn_at)[1]])
for turn in (1.0, 2.0):
    for x in (1.6, 2.5):
        for seed in range(2):
            m = Turner([(x, -3.5), (x, 3.5)], speed=1.0, start=1.0); m.turn = turn; g = Gaits(); rows = []
            for t, local, p, v in T.watch(T.hall(m), 5.0 + turn + 0.5, seed):
                tr = [k for k in local.tracks if k.walks or (k.hits >= 2 and np.linalg.norm(k.velocity) > 0.21)]
                gait = g.update(tr)
                if t < 4.7 or not tr: continue
                i = int(np.argmin([np.linalg.norm(k.position - p[0]) for k in tr])); rows.append((t - 5.0, v[0][1], tr[i].velocity[1], gait[i][1]))
            o = np.array(rows); z = o[np.argmin(np.abs(o[:, 2]))]
            print(f"turn {turn} s at x {x} seed {seed}: when the tracker says he stands ({z[0]:.1f} s into the turn) the remembered walk is {z[3]:.2f} m/s (truth 1.00) | " + " ".join(f"{a:.1f}:{c:.2f}/{d:.2f}" for a, b, c, d in o if 0 <= a <= turn))
