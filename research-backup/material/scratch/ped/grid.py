"""Closed loop in the plane against one person who walks straight across the way. Which meetings end in contact, and which of them could have been avoided?
grid.py oracle OUT.json | grid.py plan OUT.json [key:value,...]      (settings of the local planner; navigator settings start with n.)"""
import itertools, json, sys, time
from types import SimpleNamespace
import numpy as np
from realtime import _core
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance
from realtime.tests.test_safety_and_planner import Room

DISCS = np.array([(d.x, d.y, d.r) for d in _core.LocalPlannerConfig().footprint])
CASES = [(x, d, v) for v in (0.8, 1.2) for x in (-1.6, -1.2, -0.9, -0.7, -0.5, -0.3, 0.0, 0.3) for d in (1.4, 1.8, 2.2, 2.6, 3.0, 3.6, 4.4)]
DT = 0.02
GAIN, TAU, ACC = np.array([0.98, 0.77, 1.08]), np.array([0.33, 0.33, 0.06]), np.array([0.85, 0.6, 8.0])

def step(q, v, cmd):
    """One step of the response model for many robots at once. q, v, cmd: (n, 3)."""
    aim = cmd * np.where(np.arange(3) == 0, np.where(cmd[:, :1] > 0, 0.98, 0.90), GAIN)
    v = v + np.clip((aim - v) * (1 - np.exp(-DT / TAU)), -ACC * DT, ACC * DT)
    c, s = np.cos(q[:, 2]), np.sin(q[:, 2])
    return q + DT * np.column_stack([c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1], v[:, 2]]), v

def gap(q, p):
    c, s = np.cos(q[:, 2:3]), np.sin(q[:, 2:3])
    x, y = q[:, :1] + c * DISCS[:, 0] - s * DISCS[:, 1], q[:, 1:2] + s * DISCS[:, 0] + c * DISCS[:, 1]
    return (np.hypot(x - p[0], y - p[1]) - DISCS[:, 2]).min(1) - 0.22

def oracle(x, d, v, yaw=0.0, delay=0.12, seconds=6.0):
    """Best smallest distance over all manoeuvres of two commands, the first one held for 0 to 2 s."""
    cmds = [(a, b, 0.0) for a in (0.5, 0.25, 0.0, -0.3) for b in (-0.3, 0.0, 0.3)] + [(0.0, 0.0, 0.6), (0.0, 0.0, -0.6), (0.5, 0.0, 0.6), (0.5, 0.0, -0.6)]
    combos = [(a, b, h) for a in cmds for b in cmds for h in (0.4, 0.8, 1.2, 2.0)]
    A, B, H = (np.array([c[i] for c in combos]) for i in range(3))
    q, w = np.tile([x, 0.0, yaw], (len(combos), 1)).astype(float), np.tile([0.5, 0.0, 0.0], (len(combos), 1))
    best = np.full(len(combos), np.inf)
    for n in range(int(seconds / DT)):
        t = n * DT
        cmd = np.tile([0.5, 0.0, 0.0], (len(combos), 1)) if t < delay else np.where((t - delay < H)[:, None], A, B)
        q, w = step(q, w, cmd)
        best = np.minimum(best, gap(q, (0.0, -d + v * (t + DT))))
    k = int(np.argmax(best))
    return float(best[k]), combos[k]

def closed(x, d, v, config=None, yaw=0.0, seconds=9.0, trace=None):
    c = config() if config else NavigatorConfig()
    nav, room, seconds = LocalNavigator(c), Room(10.0), min(seconds, (d + 2.0) / v)
    view = room.view(); goal = Goal(1, np.array([4.5, 0.0]))
    q, w, out, low, queue, sent = np.array([[x, 0.0, yaw]]), np.array([[0.5, 0.0, 0.0]]), None, np.inf, [], np.array([0.5, 0.0, 0.0])
    cov = np.diag([0.004, 0.004, 0.029, 0.029])
    ms = []
    for n in range(int(seconds / DT)):
        t = n * DT; p = np.array([0.0, -d + v * t])
        if n % 5 == 0:
            view.tracks[:] = [SimpleNamespace(position=np.array([0.0, -d + v * (t - 0.05)]), velocity=np.array([0.0, v]), radius=0.21, hits=20, t=t - 0.05, covariance=cov)]
            T = np.eye(4); a = q[0] + 0.08 * np.array([np.cos(q[0, 2]) * w[0, 0] - np.sin(q[0, 2]) * w[0, 1], np.sin(q[0, 2]) * w[0, 0] + np.cos(q[0, 2]) * w[0, 1], w[0, 2]])
            T[:2, :2], T[:2, 3] = [[np.cos(a[2]), -np.sin(a[2])], [np.sin(a[2]), np.cos(a[2])]], a[:2]
            nav.accept(Guidance(t, np.eye(4), goal, np.array([q[0, :2], [4.5, 0.0]])))
            out = nav.step(t, view, T, w[0].copy(), 0.13, None, sent)
            ms.append(nav.stats.get("local_ms", 0.0))
            queue.append((t + 0.06, out.command.copy()))
        while queue and queue[0][0] <= t: goal_cmd = queue.pop(0)[1]; target = goal_cmd
        if "target" in dir() or "target" in locals():
            up = np.where(np.abs(target) > np.abs(sent), np.clip(target - sent, [-0.8 * DT, -0.8 * DT, -2 * DT], [0.8 * DT, 0.8 * DT, 2 * DT]), target - sent)
            sent = sent + up
        q, w = step(q, w, sent[None])
        g = float(gap(q, (0.0, -d + v * (t + DT)))[0]); low = min(low, g)
        if trace is not None and n % 5 == 0: trace.append((round(t, 2), *q[0].round(2), *w[0].round(2), *out.command.round(2), p[1].round(2), round(g, 2)))
    return low, float(q[0, 0]), float(np.percentile(ms, 95))

def settings(spec):
    def f():
        c = NavigatorConfig()
        for kv in filter(None, spec.split(",")):
            k, val = kv.split(":"); o, k = (c, k[2:]) if k.startswith("n.") else (c.local, k)
            setattr(o, k, type(getattr(o, k))(float(val)))
        return c
    return f

if __name__ == "__main__":
    t0 = time.time()
    if sys.argv[1] == "oracle":
        r = {f"{x},{d},{v}": oracle(x, d, v) for x, d, v in CASES}
    else:
        r = {f"{x},{d},{v}": closed(x, d, v, settings(sys.argv[3] if len(sys.argv) > 3 else "")) for x, d, v in CASES}
    json.dump(r, open(sys.argv[2], "w")); print(sys.argv[1:], round(time.time() - t0, 1), "s")
