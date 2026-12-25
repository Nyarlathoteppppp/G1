"""Finding 8: the last turn, planner and safety gate in one kinematic loop, with body sway. Own implementation."""
import sys, time
from types import SimpleNamespace
import numpy as np
from scipy.ndimage import distance_transform_edt
from realtime.config import g1
from realtime.navigation.navigator import Goal, LocalNavigator
from realtime.runtime.messages import Guidance, LocalView
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
CELL, N, O = 0.05, 100, np.array([-2.5, -2.5])

def scene(cx, cy, w, d):
    """box w deep (x) and d wide (y), centre cx, cy: surface points every 2 cm, cells that hold points, distance field"""
    xs, ys = np.arange(cx - w / 2, cx + w / 2 + 1e-9, 0.02), np.arange(cy - d / 2, cy + d / 2 + 1e-9, 0.02)
    e = np.concatenate([np.column_stack([xs, np.full(len(xs), v)]) for v in (ys[0], ys[-1])] + [np.column_stack([np.full(len(ys), v), ys]) for v in (xs[0], xs[-1])])
    st = np.ones((N, N), np.uint8)
    ij = np.floor((e - O) / CELL).astype(int); st[ij[:, 1], ij[:, 0]] = 2
    pts = np.concatenate([np.column_stack([e, np.full(len(e), z)]) for z in np.arange(0.2, 1.4, 0.1)])
    esdf = np.maximum(0, distance_transform_edt(st < 2) * CELL - 0.5 * CELL).astype(np.float32)
    return st, esdf, pts

def run(sc, start, goal_yaw, seconds, old=False, sway=0.0, seed=0, noise=0.0):
    st, esdf, pts = sc
    cfg = g1.core_config(); nav, sup = LocalNavigator(cfg.navigator), SafetySupervisor(cfg.safety)
    if old: nav._turn = nav.cfg.local
    rng = np.random.default_rng(seed); ph = rng.uniform(0, 6.28, 3)
    q, v, goal, rel = np.array(start, float), np.zeros(3), Goal(1, np.zeros(2), goal_yaw), None
    view = LocalView(0.0, st, np.zeros(st.shape, np.float32), esdf, O, SimpleNamespace(cell=CELL, moving_speed=0.35), [])
    blocked = steps = 0
    for k in range(int(10 * seconds)):
        t = 0.1 * k
        s3 = sway * np.array([0.010, 0.015, 0.02]) * np.sin(2 * np.pi * np.array([1.8, 0.9, 0.9]) * t + ph) + sway * rng.normal(0, [0.003, 0.003, 0.004])
        p = q + s3
        c, s = np.cos(p[2]), np.sin(p[2]); R = np.array([[c, -s], [s, c]]); T = np.eye(4); T[:2, :2], T[:2, 3] = R, p[:2]
        nav.accept(Guidance(t, np.eye(4), goal, np.array([p[:2], [0.0, 0.0]])))
        out = nav.step(t, view, T, v, 0.15, None, rel)
        body = np.column_stack([(pts[:, :2] + (rng.normal(0, noise, (len(pts), 2)) if noise else 0.0) - p[:2]) @ R, pts[:, 2]])
        if noise: body = body[rng.random(len(body)) < 0.5]
        if k == 0:
            for j in range(60): sup.step(SafetyInput(t - 1.3 + 0.02 * j, 0.05, 0.005, np.zeros(3), 0.05, points_body=body))
            assert sup.arm(t - 0.1)
        for j in range(5):
            o = sup.step(SafetyInput(t + 0.02 * j, 0.05, 0.005, out.command, 0.05, velocity=v, points_body=body)); rel = o.command
            v = v + (rel - v) * np.array([0.055, 0.055, 0.13])
            c, s = np.cos(q[2]), np.sin(q[2]); q = q + 0.02 * np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])
        steps += 1; blocked += "turn_blocked" in o.reasons
        if out.mode.value in ("arrived", "failed"): return out.mode.value, t, blocked / steps, q, out
    return "hangs", t, blocked / steps, q, out

if __name__ == "__main__":
    n, seed, t0 = int(sys.argv[1]), int(sys.argv[2]), time.time()
    rng = np.random.default_rng(seed)
    tab = {}
    k = 0
    while k < n and time.time() - t0 < 270:
        d, w = rng.uniform(*map(float, sys.argv[3:5])), 0.1
        a, b = rng.uniform(0.6, 1.6), -rng.uniform(0.6, 1.6)
        if rng.random() < 0.5: a, b = -a, -b
        sc = scene(d + w / 2, rng.uniform(-0.05, 0.05), w, 0.2)
        k += 1
        for name, kw in (("new, perfect", {}), ("new, sway 2 mm 3 mm 0.2 deg", {"sway": 0.2}), ("new, sway 5 mm 7 mm 0.6 deg", {"sway": 0.5}), ("new, sway 2 mm + range noise 1 cm", {"sway": 0.2, "noise": 0.01}), ("new, sway 5 mm + noise 1 cm", {"sway": 0.5, "noise": 0.01}), ("old, sway 2 mm + noise 1 cm", {"old": True, "sway": 0.2, "noise": 0.01})):
            r = run(sc, (0, 0, a), b, 60.0, seed=k, **kw)
            tab.setdefault(name, []).append(r)
    for name, rs in tab.items():
        print(f"{name:36s}", {m: sum(r[0] == m for r in rs) for m in ("arrived", "failed", "hangs")}, "median time of arrivals", round(float(np.median([r[1] for r in rs if r[0] == 'arrived'] or [np.nan])), 1))
    ex = [r for r in tab["new, sway 2 mm + range noise 1 cm"] if r[0] == "hangs"][:3]
    for r in ex: print("   hang: pose", np.round(r[3], 2).tolist(), "planned", np.round(r[4].command, 2).tolist(), "note", r[4].note, "mode", r[4].mode.value, "share of cycles blocked", round(r[2], 2))
    print("cases", k, f"{time.time() - t0:.0f} s, load {__import__('os').getloadavg()[0]:.1f}")
