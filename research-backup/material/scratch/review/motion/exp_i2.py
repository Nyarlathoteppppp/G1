"""I2: the last turn while somebody walks past close by. Smallest gap between the footprint and the person, new and old weights."""
import sys, time
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
import exp_i as e
from realtime.config import g1
from realtime.navigation.navigator import Goal, LocalNavigator
from realtime.runtime.messages import Guidance, LocalView
from realtime.safety.supervisor import SafetyInput, SafetySupervisor

FREE = np.ones((e.N, e.N), np.uint8)
ESDF = np.full(FREE.shape, 3.0, np.float32)
CIRCLE = np.linspace(0, 2 * np.pi, 40, endpoint=False)

def gap(q, p, r=0.25):
    c, s = np.cos(q[2]), np.sin(q[2])
    return min(np.hypot(q[0] + c * x - s * y - p[0], q[1] + s * x + c * y - p[1]) - d for x, y, d in e.F) - r

def run(yaw0, yaw1, p0, vel, old, seconds=14.0):
    cfg = g1.core_config()
    nav, sup = LocalNavigator(cfg.navigator), SafetySupervisor(cfg.safety)
    if old: nav._turn = nav.cfg.local
    q, v, goal, p = np.array([0, 0, yaw0], float), np.zeros(3), Goal(1, np.zeros(2), yaw1), np.array(p0, float)
    rel, low, at = None, np.inf, 0.0
    for k in range(int(10 * seconds)):
        t = 0.1 * k
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(t, np.eye(4), goal, np.array([q[:2], [0.0, 0.0]])))
        track = SimpleNamespace(hits=10, velocity=np.array(vel), position=p.copy(), t=t, radius=0.25, covariance=np.diag([0.01, 0.01, 0.01, 0.01]))
        view = LocalView(t, FREE, np.zeros(FREE.shape, np.float32), ESDF, e.ORIGIN, SimpleNamespace(cell=e.CELL, moving_speed=0.35), [track])
        out = nav.step(t, view, T, v, 0.15, None, rel)
        def points():
            xy = (p + 0.25 * np.column_stack([np.cos(CIRCLE), np.sin(CIRCLE)]) - q[:2]) @ np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
            return np.concatenate([np.column_stack([xy, np.full(len(xy), z)]) for z in (0.5, 0.8, 1.1, 1.4)])
        if k == 0:
            for j in range(40): sup.step(SafetyInput(t - 1.0 + 0.02 * j, 0.05, 0.005, np.zeros(3), 0.05, points_body=points()))
            assert sup.arm(t - 0.1)
        for j in range(5):
            s = sup.step(SafetyInput(t + 0.02 * j, 0.05, 0.005, out.command, 0.05, velocity=v, points_body=points()))
            rel = s.command
            v = v + (rel - v) * np.array([0.055, 0.055, 0.13])
            R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
            q += 0.02 * np.array([*(R @ v[:2]), v[2]]); p += 0.02 * np.array(vel)
            g = gap(q, p)
            if g < low: low, at = g, t
    return low, at, out.mode.value, np.round(q, 2)

if __name__ == "__main__":
    rng = np.random.default_rng(int(sys.argv[1])); n = int(sys.argv[2])
    rows, t0 = [], time.time()
    while len(rows) < n and time.time() - t0 < 270:
        yaw0, yaw1, a, side, speed = *rng.uniform(-np.pi, np.pi, 3), rng.uniform(0.5, 0.9) * rng.choice([-1, 1]), rng.uniform(0.6, 1.3)
        u, w = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        p0 = side * w - u * speed * rng.uniform(1.0, 4.0)
        stand = min(gap((0, 0, yaw0), p0 + u * s) for s in np.linspace(0, 8, 400))
        r = [run(yaw0, yaw1, p0, speed * u, old) for old in (False, True)]
        rows.append((r[0][0], r[1][0], stand, r[0][2], r[1][2]))
        if r[0][0] < 0 and r[0][0] < r[1][0] - 0.03 and sum(x[0] < 0 and x[0] < x[1] - 0.03 for x in rows) <= 4:
            print(f"start yaw {yaw0:.2f} goal yaw {yaw1:.2f}, person from {np.round(p0, 2).tolist()} with {np.round(speed * u, 2).tolist()} m/s: new gap {r[0][0]:.3f} at {r[0][1]:.1f} s {r[0][2:]}, old {r[1][0]:.3f} at {r[1][1]:.1f} s {r[1][2:]}, a robot that stands still {stand:.3f}", flush=True)
    x = np.array([[a, b, c] for a, b, c, *_ in rows])
    print("cases", len(x))
    for i, name in enumerate(("new", "old", "standing still")):
        print(f"{name:15s} contact (gap < 0): {(x[:, i] < 0).sum():3d}  gap < 0.05: {(x[:, i] < 0.05).sum():3d}  median gap {np.median(x[:, i]):.3f}  worst {x[:, i].min():.3f}")
