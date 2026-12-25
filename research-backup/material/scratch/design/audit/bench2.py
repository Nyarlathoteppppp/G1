"""The planar bench again, with switches for what differs from the full simulation. Same planner, navigator and gate.

run(name, seed, opt, noise=..., init=...): opt is a dict
  phase   step of the ten-hertz cycle in which the plan is made (bench: 3 = view 0.06 s old; full simulation: 0 = 0.10 s)
  commit  steps from the plan until the gate sees it (bench 0, full simulation 2)
  wire    steps from the gate until the robot obeys (bench 1, full simulation 2)
  stopper True: a reactive walker who stands is seen standing (the bench thinks that it walks)
  sway    (along, across) amplitude of the sway in the velocity
"""
import functools
from collections import deque
import numpy as np
from realtime.benchmarks import encounters as E
from realtime.navigation.navigator import GlobalPlanner, LocalNavigator, Mode, NavigatorConfig
from realtime.runtime.messages import Guidance, Report
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
from common import body_gap, disc_gap
DT, SCAN, PLAN = E.DT, E.SCAN, E.PLAN
BENCH = dict(phase=3, commit=0, wire=1, stopper=False)
FULL = dict(phase=0, commit=2, wire=2, stopper=True, stand=True)

def run(name, seed, opt=None, noise=1, config=None, begin=5.6, max_time=90.0, init=None, until=None, trace=None, hook=None, live=None, glog=None):
    o = {**BENCH, **(opt or {})}
    rng = np.random.default_rng([seed, noise])
    hall, people, start, goal = E.scenario(name, seed)
    c = config() if config else NavigatorConfig()
    n0 = 0
    if init is not None:
        begin, start = init["t"], init["q"]
        for w, s in zip(people, init["s"]): w.s = s
        n0 = int(round(init["t"] / DT))
    body, eyes, nav, planner, gate = E.Body(start, rng), E.Eyes(rng, hall.pillars), LocalNavigator(c), GlobalPlanner(c), SafetySupervisor()
    if init is not None:
        body.v[:] = init["v"]
        for w in people:                                       # they have been watched for long
            p, v = np.asarray(w.position()), np.asarray(w.velocity(init["t"]))
            eyes.tracks.append(E.SimpleNamespace(position=p.copy(), velocity=v.copy(), covariance=np.diag([.002, .002, .006, .006]), t=init["t"] - 0.1, hits=50, radius=0.21))
        gate.step(SafetyInput(init["t"] - 1.0, 0.05, 0.0, np.zeros(3), 0.0)); gate.arm(init["t"] - 0.4)
        gate._last[:] = init.get("last", np.zeros(3)); nav.drift.bias = np.array(init.get("bias", np.zeros(3)))
    task = planner.go_to(goal)
    view, out, waiting, planned = None, None, deque(), 0.0
    released, views, sent = np.zeros(3) if init is None else np.array(init.get("last", np.zeros(3))), deque(), deque()
    contacts, standing, length, last = [], {}, 0.0, body.q[:2].copy()
    prev = [np.asarray(w.position()).copy() for w in people]
    log = []
    for n in range(n0, int(max_time / DT)):
        t = n * DT
        if until is not None and t > until: break
        for w in people: w.advance(DT, t, body.q[:2])
        while sent and sent[0][0] <= n: released = sent.popleft()[1]
        body.step(t, released)
        if hook is not None and hasattr(hook, 'pose'): hook.pose(t, body.q)
        length, last = length + float(np.linalg.norm(body.q[:2] - last)), body.q[:2].copy()
        now_v = []
        for i, w in enumerate(people):
            p = np.asarray(w.position()).copy()
            now_v.append((p - prev[i]) / DT if o["stopper"] else w.velocity(t)); prev[i] = p
        P = np.array(prev)
        log.append((t, *body.q, *body.v, *P.ravel()))
        if t < begin: continue
        cs, sn = np.cos(body.q[2]), np.sin(body.q[2]); R = np.array([[cs, -sn], [sn, cs]])
        if n % SCAN == 0:
            now = [(p.copy(), v) for p, v in zip(prev, now_v)]
            eyes.look(t, body.q[:2], now)
            if o.get("stand", False):                          # my correction: somebody who stops after walking gets into the map as well
                for i, (p, v) in enumerate(now):
                    if np.linalg.norm(v) < 0.05: standing.setdefault(i, t)
                    else: standing.pop(i, None)
                still = [p for i, (p, v) in enumerate(now) if i in standing and (t - standing[i] > 0.6 or standing[i] == begin)]
            else:
                for i, (p, v) in enumerate(now): standing[i] = standing.get(i, t) if np.linalg.norm(v) < 0.05 else np.inf
                still = [p for i, (p, v) in enumerate(now) if t - standing[i] > 0.6 or standing[i] == begin]
            pts = [hall.solid[np.abs(hall.solid - body.q[:2]).max(1) < 1.6]]
            for p, _ in now:
                a = np.arctan2(*(body.q[:2] - p)[::-1]) + np.linspace(-1.3, 1.3, 40)
                pts.append(p + 0.22 * np.column_stack([np.cos(a), np.sin(a)]))
            v_ = hall.view(t, body.q[:2], eyes.copy(), still) if hook is None else hook(t, body, people, hall, eyes, still)
            views.append((t + E.SEEN, v_, np.concatenate(pts)))
        while views and views[0][0] <= t + 1e-9: _, view, points = views.popleft()
        if view is None: continue
        if n % PLAN == o["phase"]:
            planner.update(t, hall if live is None else live(hall), view if live is not None else None, None, np.eye(4), body.q[:2], Report(t, task.id, nav.mode.value, nav.replan, nav.give_up))
            nav.accept(Guidance(t, np.eye(4), planner.goal, planner.path))
            q, T = body.ahead(t, 0.08), np.eye(4)
            T[:2, :2], T[:2, 3] = [[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]], q[:2]
            res = nav.step(t, view, T, body.velocity(t), t + 0.08 - view.t, None, released, gate.state.value == "active")
            waiting.append((n + o["commit"], res, t))
            if trace is not None:
                trace.append(dict(t=t, q=body.q.copy(), v=body.velocity(t), out=res, people=[(p.copy(), v) for p, v in zip(prev, now_v)], tracks=view.tracks))
            if res.mode in (Mode.ARRIVED, Mode.FAILED): break
        while waiting and waiting[0][0] <= n: _, out, planned = waiting.popleft()
        near = (points - body.q[:2]) @ R
        x = SafetyInput(t, 0.05, 0.0, np.zeros(3) if out is None else out.command, np.inf if out is None else t - planned, velocity=body.velocity(t),
                        points_body=np.column_stack([near, np.full(len(near), 1.0)]), points_age=t - view.t)
        if gate.state.value in ("init", "ready"): gate.arm(t)
        g_ = gate.step(x); sent.append((n + o["wire"] + 1, g_.command))
        if glog is not None: glog.append((t, g_.state.value, g_.reasons, *g_.command, *x.command, *body.q, *P[0], *P[2 if len(P) > 2 else 0]))
    L = np.array(log); m = L[:, 0] >= max(begin + 0.6, 0) if init is None else L[:, 0] >= begin
    q, v = L[m, 1:4], L[m, 4:7]; P = L[m, 7:].reshape(m.sum(), -1, 2); k = P.shape[1]
    d = np.stack([disc_gap(q, P[:, j]) for j in range(k)], 1); b = np.stack([body_gap(q, P[:, j], v) for j in range(k)], 1)
    return dict(seed=seed, noise=noise, mode=nav.mode.value, time_s=round(t, 1), path_m=round(length, 2), disc=d.min(0).round(3).tolist(), body=b.min(0).round(3).tolist(),
                t_body=[round(float(L[m, 0][np.argmin(b[:, j])]), 2) for j in range(k)], log=L[m][::5])
