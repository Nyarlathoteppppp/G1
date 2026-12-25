"""Ideal walk in a hand-drawn room, with contact: a motion that would push the body into something does not take place."""
from types import SimpleNamespace
import numpy as np
from realtime.tests.test_safety_and_planner import Room
from realtime.navigation.navigator import Goal, LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Guidance, LocalView
DISCS = np.array([(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)])

def clear(room, esdf, q):
    c, s = np.cos(q[2]), np.sin(q[2])
    p = np.column_stack([q[0] + c * DISCS[:, 0] - s * DISCS[:, 1], q[1] + s * DISCS[:, 0] + c * DISCS[:, 1]])
    u = (p - room.origin) / room.cell - 0.5
    i = np.floor(u).astype(int); f = u - i
    e = lambda dx, dy: esdf[i[:, 1] + dy, i[:, 0] + dx]
    return float(((e(0, 0) * (1 - f[:, 0]) + e(1, 0) * f[:, 0]) * (1 - f[:, 1]) + (e(0, 1) * (1 - f[:, 0]) + e(1, 1) * f[:, 0]) * f[:, 1] - DISCS[:, 2]).min())

def walk(room, start, goal, goal_yaw, seconds, drift=(0, 0, 0), route=None, verbose=False, seed=None, nav=None, contacts=None):
    nav = nav or LocalNavigator(NavigatorConfig())
    q, v, g = np.array(start, float), np.zeros(3), Goal(1, np.array(goal, float), goal_yaw)
    esdf = room.esdf()
    view = LocalView(0.0, room.state, np.zeros(room.state.shape, np.float32), esdf, room.origin, SimpleNamespace(cell=room.cell, moving_speed=0.35), [])
    rng = np.random.default_rng(seed)
    last, worst, touched = None, 9.0, 0
    for k in range(int(10 * seconds)):
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4); T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(0.1 * k, np.eye(4), g, np.array([q[:2], goal], float) if route is None else route))
        moving = bool(k and np.any(cmd))
        out = nav.step(0.1 * k, view, T, v + np.array(drift) * moving, 0.15, released=cmd if k else None)
        cmd = out.command.copy()
        c0 = clear(room, esdf, q); worst = min(worst, c0)
        if verbose and (out.note, out.mode) != last:
            last = (out.note, out.mode); print(f"  {0.1*k:5.1f} s {out.mode.value}/{out.note} at ({q[0]:.2f},{q[1]:.2f},{q[2]:.2f}) cmd {np.round(out.command,2)} clear {c0:.3f}")
        if out.mode.value in ("arrived", "failed"): break
        v = v + (out.command - v) * np.array([0.25, 0.25, 0.5])
        b = v + np.array(drift) * bool(np.any(out.command))          # creep in the frame of the body, like the measured velocity
        d = 0.1 * np.array([*(R @ b[:2]), b[2]]) + (rng.normal(0, 0.004, 3) if seed is not None else 0) * bool(np.any(out.command))
        for part in (np.array([1, 1, 0]), np.array([0, 0, 1])):       # legs and turn are stopped separately
            n = q + d * part
            c1 = clear(room, esdf, n)
            if c1 < -0.01 and c1 < clear(room, esdf, q) - 1e-4:
                v = v * (1 - part); touched += 1
            else:
                q = n
    if contacts is not None: contacts.append(touched)
    return 0.1 * k, out.mode.value, q
