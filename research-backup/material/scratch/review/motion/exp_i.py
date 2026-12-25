"""I: the last turn at a goal with a post nearby, planner and safety gate in one loop. The robot does what the gate lets through."""
import sys, time
from types import SimpleNamespace
import numpy as np
from scipy.ndimage import distance_transform_edt
from realtime import _core
from realtime.config import g1
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Guidance, LocalView
from realtime.safety.supervisor import SafetyInput, SafetySupervisor

CELL, N = 0.05, 120
ORIGIN = np.array([-3.0, -3.0])
F = [(d.x, d.y, d.r) for d in _core.LocalPlannerConfig().footprint] if hasattr(_core.LocalPlannerConfig().footprint[0], "x") else [tuple(d) for d in _core.LocalPlannerConfig().footprint]

def post(x, y, s):
    """Free floor with one square post of side s centred at x, y: grid, its cells, and surface points at 3 cm."""
    st = np.ones((N, N), np.uint8)
    g = ORIGIN + (np.arange(N)[:, None] + 0.5) * CELL
    X, Y = np.meshgrid(g[:, 0], g[:, 1])
    st[(np.abs(X - x) <= s / 2 + CELL / 2 - 1e-9) & (np.abs(Y - y) <= s / 2 + CELL / 2 - 1e-9)] = 2
    u = np.linspace(-s / 2, s / 2, max(3, int(s / 0.02) + 1))
    e = np.concatenate([np.column_stack([u, np.full_like(u, k * s / 2)]) for k in (-1, 1)] + [np.column_stack([np.full_like(u, k * s / 2), u]) for k in (-1, 1)]) + [x, y]
    pts = np.concatenate([np.column_stack([e, np.full(len(e), z)]) for z in np.arange(0.2, 1.4, 0.1)])
    return st, pts, (x - s / 2, y - s / 2, x + s / 2, y + s / 2)

def gap(q, box):
    """True distance of the footprint to the post."""
    c, s = np.cos(q[2]), np.sin(q[2])
    out = np.inf
    for x, y, r in F:
        p = np.array([q[0] + c * x - s * y, q[1] + s * x + c * y])
        d = np.maximum(np.maximum(np.array(box[:2]) - p, p - np.array(box[2:])), 0)
        out = min(out, np.hypot(*d) - r)
    return out

def run(st, pts, box, start, goal_yaw, seconds=90.0, old=False, gate=True):
    cfg = g1.core_config()
    nav, sup = LocalNavigator(cfg.navigator), SafetySupervisor(cfg.safety)
    if old: nav._turn = nav.cfg.local
    q, v, goal = np.array(start, float), np.zeros(3), Goal(1, np.zeros(2), goal_yaw)
    esdf = np.maximum(0, distance_transform_edt(st < 2) * CELL - 0.5 * CELL).astype(np.float32)      # like cpp/src/local_map.cpp:468
    view = LocalView(0.0, st, np.zeros(st.shape, np.float32), esdf, ORIGIN, SimpleNamespace(cell=CELL, moving_speed=0.35), [])
    rel, low, reasons, modes = None, np.inf, {}, []
    for k in range(int(10 * seconds)):
        t = 0.1 * k
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(t, np.eye(4), goal, np.array([q[:2], [0.0, 0.0]])))
        out = nav.step(t, view, T, v, 0.15, None, rel)
        body = np.column_stack([(pts[:, :2] - q[:2]) @ R, pts[:, 2]])
        if k == 0:
            for j in range(40): sup.step(SafetyInput(t - 1.0 + 0.02 * j, 0.05, 0.005, np.zeros(3), 0.05, points_body=body))
            assert sup.arm(t - 0.1)
        for j in range(5):
            s = sup.step(SafetyInput(t + 0.02 * j, 0.05, 0.005, out.command, 0.05, velocity=v, points_body=body))
            rel = s.command if gate else out.command
            v = v + (rel - v) * np.array([0.055, 0.055, 0.13])
            R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
            q += 0.02 * np.array([*(R @ v[:2]), v[2]])
            low = min(low, gap(q, box))
        for r in s.reasons: reasons[r] = reasons.get(r, 0) + 1
        modes.append(out.mode.value)
        if out.mode.value in ("arrived", "failed"): break
    return out, q, t, low, reasons

if __name__ == "__main__":
    seed, n = int(sys.argv[1]), int(sys.argv[2])
    rng = np.random.default_rng(seed)
    count = {False: {}, True: {}}
    shown = 0
    t0 = time.time()
    done = 0
    while done < n and time.time() - t0 < 270:
        a, d, s = rng.uniform(-np.pi, np.pi), rng.uniform(0.42, 0.75), rng.choice([0.1, 0.2, 0.4])
        x, y = d * np.cos(a), d * np.sin(a)
        st, pts, box = post(x, y, s)
        yaw0, yaw1 = rng.uniform(-np.pi, np.pi, 2)
        if gap((0, 0, yaw0), box) < 0.05 or gap((0, 0, yaw1), box) < 0.05: continue      # both ends must be possible
        done += 1
        res = {}
        for old in (False, True):
            out, q, t, low, reasons = run(st, pts, box, (0, 0, yaw0), yaw1, 60.0, old)
            res[old] = (out.mode.value, round(t, 1), round(low, 3), np.round(q, 2).tolist(), reasons, out.note, np.round(out.command, 2).tolist())
            c = count[old]; key = out.mode.value if out.mode.value in ("arrived", "failed") else "neither after 60 s"
            c.setdefault(key, []).append(low)
        if res[False][0] not in ("arrived", "failed") and shown < 6:
            shown += 1
            print(f"post {s} m at {np.round([x, y], 2).tolist()} (distance {d:.2f}), start yaw {yaw0:.2f}, goal yaw {yaw1:.2f}\n    new {res[False]}\n    old {res[True]}", flush=True)
    for old in (False, True):
        print("old weights" if old else "new weights", {k: (len(v), "smallest gap [m] min/median", round(min(v), 3), round(float(np.median(v)), 3)) for k, v in count[old].items()})
    print("cases", done)
