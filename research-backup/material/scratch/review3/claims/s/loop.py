"""loop.py VARIANT TURN K,K,... [SEEDS]: the cases of the turn grid in the plane, but the robot sees through the simulated LiDAR and the real local map and tracker
(not through scripted tracks). VARIANT final | kept (memory of the walk corrected) | off."""
import sys, time, numpy as np
import realtime.tests.test_people as T
from realtime import _core
from realtime.benchmarks import encounters as E
from realtime.config import g1
from realtime.navigation import navigator as N
from realtime.runtime.messages import Goal, Guidance, LocalView
from realtime.safety.supervisor import SafetyConfig
from realtime.simulation.sensors import Mid360
from realtime.simulation.synthetic import _Track
variant, turn = sys.argv[1], float(sys.argv[2]); K = [float(k) for k in sys.argv[3].split(",")]; seeds = int(sys.argv[4]) if len(sys.argv) > 4 else 1; E.TURN = turn
def kept(self, tracks):
    h = self.__dict__.setdefault("_h", {}); out = []
    for k in tracks:
        v = np.array(k.velocity, float); q = [x for x in h.get(k.id, []) if k.t - x[0] <= self.memory] + [(k.t, v)]; h[k.id] = q
        top = max(q, key=lambda x: np.linalg.norm(x[1]))[1]; out.append(v if np.linalg.norm(v) >= 0.8 * np.linalg.norm(top) else top)
    return out
if variant == "kept": N.Gaits.update = kept
if variant == "off": N.Gaits.update = lambda self, tracks: [np.array(k.velocity, float) for k in tracks]
def config():
    c = N.NavigatorConfig()
    if variant == "off": c.local.p_turn = 0.0
    return c
class Who:
    radius, height = 0.22, 1.70
    def __init__(self, distance, speed, k): self.d, self.v, self.back = distance, speed, (distance + k * speed) / speed
    def at(self, t):
        y = self.v * (min(t, self.back) + E.turned(t - self.back)[0]) - self.d if t > -2.5 else -self.v * 2.5 - self.d
        return np.array([0.0, y])
def case(distance, speed, k, seed, before=0.8, late=0.05):
    who, rng = Who(distance, speed, k), np.random.default_rng(seed)
    w = T.World(name="hall").floor(-8, -9, 8, 9).wall(-7, -8.5, 7, -8.5).wall(-7, 8.5, 7, 8.5); w.walkers = [who]; who.position = lambda: who.at(0.0)
    scene, ids = w.scene(); lidar, local = Mid360(rng), _core.LocalMap(g1.core_config().local_map)
    base = np.eye(4); base[2, 3] = 0.75; base = base @ np.asarray(g1.T_BODY_IMU)
    def look(t, foot):
        M = base.copy(); M[:2, 3] += foot; scene.move(ids[0], (*who.at(t), 0.85), np.eye(3, dtype=np.float32))
        still = _Track(-100.0, 100.0, np.repeat(M[None, :3, :3], 3, 0), np.repeat(M[None, :3, 3], 3, 0)); o = (M @ np.asarray(g1.T_IMU_LIDAR))[:3, 3]
        xyz = lidar.scan(scene, still, t).xyz @ (M[:3, :3] @ np.asarray(g1.T_IMU_LIDAR)[:3, :3]).T + o
        local.update(t + 10.0, xyz.astype(np.float32), o, np.array([*foot, 0.0]))
    start = np.array([-before, 0.0]); local.assume_free(start[0] - 1.0, 0.0, 1.0, 0.0)
    for n in range(-20, 0): look(0.1 * n - late, start + [0.05 * n, 0.0])
    nav, body, acc, goal = N.LocalNavigator(config()), E.Body((*start, 0.0), np.random.default_rng(0)), SafetyConfig().acc_v * E.DT, Goal(1, np.array([4.0, 0.0]))
    discs = np.array([(d.x, d.y, d.r) for d in nav.cfg.local.footprint]); sent = np.array([0.5, 0.0, 0.0]); body.v[:] = aim = sent; waiting, low, when = [], np.inf, 0.0
    seconds = (distance + 2 * k * speed + 0.5) / speed + turn; past = [body.q[:2].copy()] * 4
    for n in range(int(seconds / E.DT)):
        t = n * E.DT
        if n % 5 == 0:
            look(t - late, past[-3]); v = LocalView.of(t - late + 10.0, local); q = body.ahead(t, 0.08)
            nav.accept(Guidance(t + 10.0, np.eye(4), goal, np.array([body.q[:2], goal.position])))
            waiting.append((t + E.SENT, nav.step(t + 10.0, v, T.make(T.rot("z", q[2]), [*q[:2], 0.0]), body.velocity(t), 0.13, None, sent).command))
        if waiting and waiting[0][0] <= t: aim = waiting.pop(0)[1]
        sent = np.where(np.abs(aim) > np.abs(sent), sent + np.clip(aim - sent, -acc, acc), aim); body.step(t, sent); past.append(body.q[:2].copy())
        hull = body.q[:2] + discs[:, :2] @ T.rot("z", body.q[2])[:2, :2].T
        g = float((np.linalg.norm(hull - who.at(t + E.DT), axis=1) - discs[:, 2]).min()) - 0.22
        if g < low: low, when = g, t
    return low, when - distance / speed, body.q[0]
if __name__ == "__main__":
    t0, G = time.time(), []
    for d in (0.8, 1.1, 1.4):
        for s in (0.8, 1.0, 1.2):
            r = [case(d, s, k, seed) for k in K for seed in range(seeds)]; G += [x[0] for x in r]
            print(f"{variant} turn {turn} distance {d} speed {s}: " + " ".join(f"{x[0]:5.2f}@{x[1]:3.1f}" for x in r), flush=True)
    G = np.array(G); print(f"{variant} turn {turn} s, turns {K} s after he passed: contacts {(G < 0).sum()} of {len(G)}, deeper than 5 cm {(G < -0.05).sum()}, deepest {G.min():.2f} | {time.time()-t0:.0f} s", flush=True)
