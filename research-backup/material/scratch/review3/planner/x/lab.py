"""Own planar laboratory on top of realtime.benchmarks.encounters: any hall, any people; the real navigator, planner, gate, tracker filter."""
import numpy as np, functools
from types import SimpleNamespace
from realtime import _core
from realtime.benchmarks import encounters as E
from realtime.navigation import navigator as N
from realtime.navigation.navigator import NavigatorConfig
Gaits = getattr(N, "Gaits", object)
if not hasattr(_core.LocalMapConfig(), "turning_time"):          # the version before the change
    class OldEyes(E.Eyes):
        def __init__(self, *a, **k):
            super().__init__(*a, **k); c = self.c
            self.c = SimpleNamespace(**{n: getattr(c, n) for n in dir(c) if not n.startswith("_") and not callable(getattr(c, n))}, turning_time=0.8)
    E.Eyes = OldEyes

BEGIN = 5.6      # the robot sees people from here on, may walk 0.6 s later

class Hall(E.Hall):
    """boxes: (x0, y0, x1, y1, value): 2 wall, 3 drop, 0 unknown"""
    def __init__(self, box, pillars=(), boxes=()):
        super().__init__(box, list(pillars))
        for x0, y0, x1, y1, v in boxes:
            self.state[(self.x > x0) & (self.x < x1) & (self.y > y0) & (self.y < y1)] = v
        self.esdf = np.maximum(0, (_core.distance_transform((self.state >= 2).astype(np.uint8)) - 0.5) * E.CELL).astype(np.float32)
        j, i = np.nonzero((self.state == 2) & (self.esdf <= 0))
        self.solid = np.column_stack([self.x[j, i], self.y[j, i]])

class Way:
    """Somebody whose position is a function of the time since BEGIN."""
    radius = 0.22
    def __init__(self, f): self.f, self.t = f, -BEGIN
    def advance(self, dt, now, robot): self.t = now - BEGIN
    def position(self): return np.asarray(self.f(self.t), float)

def line(a, u, speed, t0=0.0, away=(1e3, 1e3)):
    """walks from a in direction u from t0 on"""
    a, u = np.array(a, float), np.array(u, float); u = u / np.linalg.norm(u)
    return Way(lambda t: a + u * speed * max(0.0, t - t0))

def shuttle(a, b, speed, turn=1.0, phase=0.0):
    """to and fro between a and b; needs `turn` seconds to turn round"""
    a, b = np.array(a, float), np.array(b, float); L = np.linalg.norm(b - a); u = (b - a) / L
    T = L / speed + turn
    def f(t):
        t = (t + phase) % (2 * T); back = t >= T; t = t - T if back else t
        s = speed * t if t < L / speed else L + speed * ((t - L / speed) - (t - L / speed) ** 2 / turn)
        return b - u * s if back else a + u * s
    return Way(f)

def go(hall, people, start, goal, seed=0, config=None, max_time=90.0, yaw=None, hook=None):
    """Returns the dict of E.run plus time of arrival counted from BEGIN + 0.6, the smallest static clearance of the footprint, standing time ..."""
    real, tr = E.scenario, []
    E.scenario = lambda name, s: (hall, people, start, goal)
    try: r = E.run("lab", seed, config, max_time=max_time, trace=tr)
    finally: E.scenario = real
    c = NavigatorConfig().local; discs = np.array([(d.x, d.y, d.r) for d in c.footprint])
    q = np.array([x["q"] for x in tr]); t = np.array([x["t"] for x in tr]); cmd = np.array([x["out"].command for x in tr])
    cs, sn = np.cos(q[:, 2]), np.sin(q[:, 2]); low = np.full(len(q), np.inf)
    for dx, dy, dr in discs:
        px, py = q[:, 0] + cs * dx - sn * dy, q[:, 1] + sn * dx + cs * dy
        i, j = np.floor((px - hall.origin[0]) / E.CELL).astype(int), np.floor((py - hall.origin[1]) / E.CELL).astype(int)
        low = np.minimum(low, hall.esdf[j, i] - dr)
    v = np.linalg.norm(np.diff(q[:, :2], axis=0), axis=1) / np.maximum(np.diff(t), 1e-6)
    r.update(took=round(r["time_s"] - BEGIN - 0.6, 1), static=round(float(low.min()), 3), stood=round(float((v < 0.08).sum() * 0.1), 1),
             aside=round(float(np.abs(q[:, 1] - q[0, 1]).max()), 2), trace=tr, q=q, t=t - BEGIN, cmd=cmd, clear=low)
    return r

class Peak(Gaits):
    """What the docstring of Gaits says: the velocity before somebody slowed down, within the last `memory` seconds."""
    def update(self, tracks):
        known, self._known, out = self._known, {}, []
        for k in tracks:
            v = np.array(k.velocity, float); h = [x for x in known.get(k.id, (0, 0, []))[2] if k.t - x[0] <= self.memory and x[0] < k.t] + [(k.t, v)]
            top = max(h, key=lambda x: np.linalg.norm(x[1]))[1]
            g = v if np.linalg.norm(v) >= 0.8 * np.linalg.norm(top) else top
            self._known[k.id] = (k.t, g, h); out.append(g)
        return out
