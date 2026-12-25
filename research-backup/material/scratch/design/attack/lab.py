"""Bench for attacking the design. The run loop is the one of realtime/benchmarks/encounters.py, with more kinds of rooms, scripted
people, goals with a heading, false tracks, and a choice of planners:
  old     the planner of the frozen snapshot
  mine    prototype of the written design (cpp/plan2_tail.cpp), settings k:v
  eng     the engineer's draft of 12:04 (eng1/), settings k:v
"""
import sys, types, json, os
from collections import deque
from types import SimpleNamespace
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import realtime
from realtime import _core as OLD
import importlib
PLANNERS = {"old": OLD}
for n, m in (("mine", "_plan2"), ("eng", "_plan3"), ("eng2", "_plan4"), ("rem", "_plan5")):
    try: PLANNERS[n] = importlib.import_module(m)
    except ImportError: pass

class Proxy(types.ModuleType):
    """`_core` whose planner can be exchanged."""
    use, calls, soft, told, last = "old", None, 1e9, None, np.zeros(3)
    def __getattr__(self, k):
        if k.startswith("__"): raise AttributeError(k)
        if k == "plan_local": return self._plan
        m = PLANNERS[Proxy.use]
        return getattr(m, k) if hasattr(m, k) else getattr(OLD, k)
    def _plan(self, *a):
        m = PLANNERS[Proxy.use]
        if Proxy.use == "rem": a[9].last = Proxy.last
        r = m.plan_local(*a, Proxy.soft) if Proxy.use == "mine" else m.plan_local(*a, Proxy.told) if Proxy.use in ("eng2", "rem") else m.plan_local(*a)
        if Proxy.calls is not None: Proxy.calls.append(dict(limit=a[6], soft=Proxy.soft, ms=r.ms, command=np.array(r.command), score=r.score, contact=r.time_to_contact, evaluated=getattr(r, "evaluated", 0), rollouts=getattr(r, "rollouts", 0), unavoidable=getattr(r, "unavoidable", np.nan),
                                                            args=(a if KEEP else None)))
        return r
KEEP = False
P = Proxy("realtime._core"); realtime._core = P; sys.modules["realtime._core"] = P
from realtime.navigation import navigator as N
from realtime.benchmarks import encounters as E
from realtime.navigation.navigator import GlobalPlanner, LocalNavigator, Mode, NavigatorConfig
from realtime.runtime.messages import Guidance, Report
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
DT, SCAN, PLAN, SEEN, SENT, CELL, WINDOW = E.DT, E.SCAN, E.PLAN, E.SEEN, E.SENT, E.CELL, E.WINDOW

_limit = LocalNavigator._blind_limit
def blind(self, b, pose):
    v = _limit(self, b, pose)
    Proxy.soft = v if np.isfinite(v) else 1e9
    return np.inf if self.cfg.local.__class__.__module__ == "_plan2" and getattr(self, "_soft", False) else v
LocalNavigator._blind_limit = blind

DESIGN = "avoid:1,w_avoid:40,w_dynamic_hit:2,commit:1.08,soft_limit:1"
def config(spec: str):
    """old | mine[=k:v,...] | design[=k:v,...] | eng[=k:v,...]; n.k for the navigator"""
    name, _, kv = spec.partition("=")
    if name == "design": name, kv = "mine", DESIGN + ("," + kv if kv else "")
    if name == "new": name = "eng2"
    if name == "draft": name, kv = "eng", "w_trapped:40,w_dynamic_hit:2" + ("," + kv if kv else "")
    Proxy.use = name
    c = NavigatorConfig(local=PLANNERS[name].LocalPlannerConfig(), grid=PLANNERS[name].GridPlannerConfig())
    for x in filter(None, kv.split(",")):
        k, v = x.split(":"); o, k = (c, k[2:]) if k.startswith("n.") else (c.local, k)
        assert hasattr(o, k), k
        setattr(o, k, type(getattr(o, k))(float(v)))
    return c

class Room(E.Hall):
    """Hall with additional walls, given as boxes (x0, y0, x1, y1)."""
    def __init__(self, box, pillars=(), walls=()):
        super().__init__(box, list(pillars))
        for x0, y0, x1, y1 in walls:
            self.state[(self.x > x0) & (self.x < x1) & (self.y > y0) & (self.y < y1)] = 2
        self.esdf = np.maximum(0, (OLD.distance_transform((self.state >= 2).astype(np.uint8)) - 0.5) * CELL).astype(np.float32)
        j, i = np.nonzero((self.state == 2) & (self.esdf <= 0))
        self.solid = np.column_stack([self.x[j, i], self.y[j, i]])
        self.walls = walls

class Script:
    """Somebody who walks along points at given times: [(t, x, y), ...]; stands before and after."""
    def __init__(self, *points, radius=0.22):
        p = np.array(points, float); self.t, self.r, self.radius, self.now = p[:, 0], p[:, 1:], radius, 0.0
    def advance(self, dt, now, robot): self.now = now
    def position(self): return np.array([np.interp(self.now, self.t, self.r[:, k]) for k in (0, 1)])
    def velocity(self, now):
        k = int(np.searchsorted(self.t, now, "right")) - 1
        return np.zeros(2) if k < 0 or k + 1 >= len(self.t) else (self.r[k + 1] - self.r[k]) / (self.t[k + 1] - self.t[k])

class Beside:
    """Somebody who keeps a place relative to the robot: `ahead`, `side` in the direction of the way (+x). Walks at most `speed`."""
    radius = 0.22
    def __init__(self, ahead, side, start=6.2, speed=1.3): self.d, self.t0, self.v, self.p, self.speed, self.now = np.array([ahead, side], float), start, np.zeros(2), None, speed, 0.0
    def advance(self, dt, now, robot):
        self.now = now
        if self.p is None: self.p = np.asarray(robot[:2]) + self.d
        if now < self.t0: self.v = np.zeros(2); return
        e = np.asarray(robot[:2]) + self.d - self.p; want = e / 0.5; n = np.linalg.norm(want)
        self.v += np.clip((want * min(1, self.speed / max(n, 1e-6)) - self.v), -2 * dt, 2 * dt); self.p = self.p + dt * self.v
    def position(self): return self.p if self.p is not None else np.zeros(2)
    def velocity(self, now): return self.v

def run(scene, spec, seed=0, begin=5.6, max_time=60.0, trace=None, noise=0.025):
    """scene: dict(hall, people, start, goal[, yaw][, false]) or the name of a scene of encounters.py."""
    c = config(spec); rng = np.random.default_rng([seed, 1])
    if isinstance(scene, str): hall, people, start, goal = E.scenario(scene, seed); s = {}
    else: s = scene; hall, people, start, goal = s["hall"], s["people"], s["start"], s["goal"]
    body, eyes, nav, planner, gate = E.Body(start, rng), E.Eyes(rng, hall.pillars, noise), LocalNavigator(c), GlobalPlanner(c), SafetySupervisor()
    if spec.startswith("design") or "soft_limit:1" in spec: nav._soft = True
    task, discs = planner.go_to(goal, s.get("yaw")), np.array([(d.x, d.y, d.r) for d in c.local.footprint])
    view, out, planned, released, views, sent = None, None, 0.0, np.zeros(3), deque(), deque()
    contacts, standing, last, length, t, gap, past = [], {}, body.q[:2].copy(), 0.0, 0.0, np.inf, deque(maxlen=int(0.5 / DT))
    Proxy.calls = calls = []; cmds, wall, stood = [], np.inf, 0.0
    for n in range(int(max_time / DT)):
        t = n * DT
        for w in people: w.advance(DT, t, body.q[:2])
        while sent and sent[0][0] <= t: released = sent.popleft()[1]
        body.step(t, released); past.append(body.q[:2].copy())
        length, last = length + float(np.linalg.norm(body.q[:2] - last)), body.q[:2].copy()
        cs, sn = np.cos(body.q[2]), np.sin(body.q[2]); R = np.array([[cs, -sn], [sn, cs]])
        if n % 5 == 0 and len(hall.solid):
            q = body.q[:2] + discs[:, :2] @ R.T
            near = hall.solid[np.abs(hall.solid - body.q[:2]).max(1) < 1.0]
            if len(near): wall = min(wall, float((np.linalg.norm(near[:, None] - q[None], axis=2) - discs[:, 2]).min()) - 0.5 * CELL)
        for i, w in enumerate(people):
            p = np.asarray(w.position())
            near = float((np.linalg.norm(body.q[:2] + discs[:, :2] @ R.T - p, axis=1) - discs[:, 2]).min()) - w.radius
            gap = min(gap, near)
            if near < 0:
                if contacts and contacts[-1]["who"] == i and t - contacts[-1]["until"] < 0.5: contacts[-1]["until"] = round(t, 2)
                else:
                    v, d = (body.q[:2] - past[0]) / max(len(past) * DT, DT), p - body.q[:2]
                    contacts.append({"t": round(t, 2), "until": round(t, 2), "who": i, "approach": round(float(v @ d / np.linalg.norm(d)), 2), "allowed": gate.state.value == "active", "mode": nav.mode.value})
        if t < begin: continue
        if n % SCAN == 0:
            now = [(np.asarray(w.position()).copy(), w.velocity(t)) for w in people]
            eyes.look(t, body.q[:2], now + (s["false"](t, body.q, rng) if "false" in s else []))
            for i, (p, v) in enumerate(now): standing[i] = standing.get(i, t) if np.linalg.norm(v) < 0.05 else np.inf
            still = [p for i, (p, v) in enumerate(now) if t - standing[i] > 0.6 or standing[i] == begin]
            pts = [hall.solid[np.abs(hall.solid - body.q[:2]).max(1) < 1.6]]
            for p, _ in now:
                a = np.arctan2(*(body.q[:2] - p)[::-1]) + np.linspace(-1.3, 1.3, 40)
                pts.append(p + 0.22 * np.column_stack([np.cos(a), np.sin(a)]))
            views.append((t + SEEN, hall.view(t, body.q[:2], eyes.copy(), still), np.concatenate(pts)))
        while views and views[0][0] <= t: _, view, points = views.popleft()
        if view is None: continue
        if n % PLAN == 3:
            if nav.mode in (Mode.ARRIVED, Mode.FAILED) and not s.get("stay"): break
            planner.update(t, hall, None, None, np.eye(4), body.q[:2], Report(t, task.id, nav.mode.value, nav.replan, nav.give_up))
            nav.accept(Guidance(t, np.eye(4), planner.goal, planner.path))
            q, T = body.ahead(t, 0.08), np.eye(4)
            T[:2, :2], T[:2, 3] = [[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]], q[:2]
            Proxy.soft = 1e9; k = len(calls); Proxy.told = np.asarray(released, float) if gate.state.value == 'active' else np.zeros(3); Proxy.last = np.zeros(3) if out is None else np.asarray(out.command, float)
            out, planned = nav.step(t, view, T, body.velocity(t), t + 0.08 - view.t, None, released, gate.state.value == "active"), t
            cmds.append(np.array(out.command)); stood += 0.1 * (gate.state.value == "active" and not np.any(out.command))
            if trace is not None:
                trace.append(dict(t=t, q=body.q.copy(), v=body.velocity(t), out=out, mode=nav.mode.value, people=[(np.asarray(w.position()).copy(), np.array(w.velocity(t))) for w in people], tracks=view.tracks, call=calls[-1] if len(calls) > k else None, released=released.copy()))
        near = (points - body.q[:2]) @ R
        x = SafetyInput(t, 0.05, 0.0, np.zeros(3) if out is None else out.command, np.inf if out is None else t - planned, velocity=body.velocity(t),
                        points_body=np.column_stack([near, np.full(len(near), 1.0)]), points_age=t - view.t)
        if gate.state.value in ("init", "ready"): gate.arm(t)
        sent.append((t + SENT - DT, gate.step(x).command))
    ms = np.array([k["ms"] for k in calls] or [0.0]); C = np.array(cmds) if cmds else np.zeros((1, 3)); Proxy.calls = None
    d = np.linalg.norm(np.diff(C[:, :2], axis=0), axis=1)
    return {"seed": seed, "spec": spec, "mode": nav.mode.value, "time_s": round(t, 1), "path_m": round(length, 2), "contacts": [k for k in contacts if k["allowed"]], "gap_m": round(gap, 3), "wall_m": round(wall, 3),
            "jumps_per_s": round(float((d > 0.25).sum() / max(1, len(d)) * 10), 2), "stood_s": round(stood, 1), "ms_p50": round(float(np.median(ms)), 2), "ms_p95": round(float(np.percentile(ms, 95)), 2), "ms_max": round(float(ms.max()), 2),
            "events": [e for _, e in gate.events if "latched" in e], "x_end": round(float(body.q[0]), 2)}

def show(r):
    c = "; ".join(f"t={k['t']} who={k['who']} approach={k['approach']} {k['mode']}" for k in r["contacts"])
    return f"{r['spec'][:60]:60s} seed {r['seed']} {r['mode']:8s} {r['time_s']:5.1f} s stood {r['stood_s']:4.1f} s gap {r['gap_m']:5.2f} wall {r['wall_m']:5.2f} jumps/s {r['jumps_per_s']:4.2f} ms {r['ms_p50']:5.1f}/{r['ms_p95']:5.1f}/{r['ms_max']:5.1f} {'CONTACT ' + c if c else ''} {r['events'] or ''}"

def brief(trace, who, lo, hi, step=1):
    for k in [k for k in trace if lo <= k["t"] <= hi][::step]:
        p, v = k["people"][who]; q = k["q"]; o = k["out"]; c = k["call"] or {}
        d = p - q[:2]; cs, sn = np.cos(q[2]), np.sin(q[2])
        print(f"{k['t']:6.2f} robot {q[0]:5.2f} {q[1]:5.2f} {q[2]:5.2f} v {k['v'][0]:5.2f} {k['v'][1]:5.2f} | person at {cs*d[0]+sn*d[1]:5.2f} ahead {-sn*d[0]+cs*d[1]:5.2f} left, v {v[0]:5.2f} {v[1]:5.2f} | cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} released {k['released'][0]:5.2f} {k['released'][1]:5.2f} score {c.get('score', np.nan):6.2f} unavoidable {c.get('unavoidable', np.nan):4.2f} contact {c.get('contact', np.nan):4.2f} ms {c.get('ms', np.nan):5.1f} {k['mode']}")
