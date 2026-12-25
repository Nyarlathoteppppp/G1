"""grid2.py VARIANT TURN K0 K1 DK [BEFORE]: `cross` of the tests for people who need TURN s to turn round; VARIANT final | off (the planner does not
count with turning round: gait = present velocity, p_turn = 0) | anything of the form key:value,... for the local planner."""
import sys, time, numpy as np
import realtime.tests.test_people as T
from realtime.benchmarks import encounters as E
from realtime.navigation import navigator as N
v, turn, k0, k1, dk = sys.argv[1], *map(float, sys.argv[2:6]); before = float(sys.argv[6]) if len(sys.argv) > 6 else 0.8; E.TURN = turn
real = N.NavigatorConfig
def config():
    c = real()
    if v == "off": c.local.p_turn = 0.0
    elif v not in ("final", "kept"):
        for kv in v.replace("kept,", "").split(","): k, x = kv.split(":"); setattr(c.local, k, float(x))
    return c
if v == "off": N.Gaits.update = lambda self, tracks: [np.array(k.velocity, float) for k in tracks]
def kept(self, tracks):
    """The fastest velocity of the last `memory` seconds, as long as he is slower than 0.8 of it."""
    h = self.__dict__.setdefault("_h", {}); out = []
    for k in tracks:
        v = np.array(k.velocity, float); q = [x for x in h.get(k.id, []) if k.t - x[0] <= self.memory] + [(k.t, v)]; h[k.id] = q
        top = max(q, key=lambda x: np.linalg.norm(x[1]))[1]; g = v if np.linalg.norm(v) >= 0.8 * np.linalg.norm(top) else top
        self._known[k.id] = k.t, g; out.append(g)
    return out
if v.startswith("kept"): N.Gaits.update = kept
T.NavigatorConfig = config
K = np.arange(k0, k1 + 1e-9, dk); g = []; end = []; t0 = time.time()
for d in (0.8, 1.1, 1.4):
    for s in (0.8, 1.0, 1.2):
        r = [T.cross(before, d, s, turn=k * s) for k in K]; g.append([x[0] for x in r]); end.append([x[1][0] for x in r])
g = np.array(g)
print(f"{v}, person turns in {turn} s, before {before}: contacts {(g < 0).sum()} of {g.size} ({(g<0).mean():.0%}), deeper than 5 cm {(g < -0.05).sum()}, deepest {g.min():.3f} m | by moment of the turn " + " ".join(f"{k:.2f}:{n}" for k, n in zip(K, (g < 0).sum(0))) + f" | {time.time()-t0:.0f} s", flush=True)
