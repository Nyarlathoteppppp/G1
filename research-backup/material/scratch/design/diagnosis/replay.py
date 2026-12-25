"""Planar counterfactual: follow a recording of the full simulation until t0, then let the real navigator, planner and gate act in the
response model of encounters. replay.py [--seeds N] [--before 3.5,3.0,2.5] [--runs 1009,...] [--set key:value,...] [--trace]"""
import argparse, json
from collections import deque
import numpy as np
from common import RUNS, load, hull_gap
from realtime.benchmarks import encounters as E
from realtime.navigation.navigator import GlobalPlanner, LocalNavigator, Mode, NavigatorConfig
from realtime.runtime.messages import Guidance, Report
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
from realtime.simulation.world import SCENES
from body import simulate

DT = E.DT


def make(spec):
    c = NavigatorConfig()
    for kv in filter(None, (spec or "").split(",")):
        k, v = kv.split(":"); o, k = (c, k[2:]) if k.startswith("n.") else (c.local, k)
        assert hasattr(o, k), k
        setattr(o, k, type(getattr(o, k))(float(v)))
    return c


class Oracle(E.Eyes):
    """Knows positions and velocities of everybody at once."""
    def look(self, t, eye, people):
        from types import SimpleNamespace
        self.tracks = [SimpleNamespace(position=np.array(p, float), velocity=np.array(v, float), covariance=np.diag([1e-4, 1e-4, 1e-4, 1e-4]), t=t, hits=9, radius=0.21) for p, v in people if np.linalg.norm(v) > 0.05]


class TrueVelocity(E.Eyes):
    """The tracker as it is, but it knows the velocity at once."""
    scale, true = 1.0, True
    def look(self, t, eye, people):
        super().look(t, eye, people); self._now = people
    def copy(self):
        out = super().copy()
        for k in out:
            k.covariance = k.covariance.copy(); k.covariance[2:, 2:] *= self.scale
            if self.true and k.hits >= 2:
                i = int(np.argmin([np.linalg.norm(p - k.position) for p, v in self._now])); k.velocity = np.array(self._now[i][1], float)
        return out


class SmallSigma(TrueVelocity):
    """The tracker as it is, but it reports a third of the uncertainty of the velocity."""
    scale, true = 1 / 9, False


class Both(TrueVelocity):
    scale, true = 1 / 9, True


EYES = E.Eyes
KINDS = dict(real=E.Eyes, oracle=Oracle, true_v=TrueVelocity, small_sigma=SmallSigma, both=Both)


def replay(seed, before, noise_seed, config=None, after=12.0, trace=None, d=None):
    d = d or load(seed); C = d["calls"]; tc, who = RUNS[seed]; t0 = tc - before
    T = np.array([c["t"] for c in C]); Q = np.array([c["true"] for c in C]); Q[:, 2] = np.unwrap(Q[:, 2]); S = np.array([c["sent"] for c in C])
    rng = np.random.default_rng([seed, noise_seed])
    w = SCENES["crossing"](); people = w.walkers
    hall = E.Hall((-2.0, -5.0, 12.0, 5.0), [(x, y, 0.25) for x in (3.0, 7.0) for y in (3.2, -3.2)])
    c = config or NavigatorConfig()
    body, eyes, nav, planner, gate = E.Body(Q[0], rng), EYES(rng, hall.pillars), LocalNavigator(c), GlobalPlanner(c), SafetySupervisor()
    task = planner.go_to(w.goal[:2])
    view, out, planned, released, views, sent = None, None, 0.0, np.zeros(3), deque(), deque()
    begin = max(5.6, t0 - 2.5); n0 = int(round(begin / DT)); n = 0; standing = {}
    # people up to the beginning
    for k in range(n0):
        t = k * DT; q = [np.interp(t, T, Q[:, j]) for j in range(3)]
        for p in people: p.advance(DT, t, np.array(q[:2]))
    gap = np.full(3, np.inf); contacts = []; free = False; res = None
    for n in range(n0, int((t0 + after) / DT)):
        t = n * DT; free_now = t >= t0 - 1e-9
        for p in people: p.advance(DT, t, body.q[:2])
        if not free_now:
            body.q = np.array([np.interp(t, T, Q[:, j]) for j in range(3)]); released = np.array([np.interp(t, T, S[:, j]) for j in range(3)])
            # what the response model does with the same commands gives the velocity without the sway
            aim = released * [0.98 if released[0] > 0 else 0.90, 0.77, 1.08]
            dv = (aim - body.v) * (1 - np.exp(-DT / np.array([0.33, 0.33, 0.06]))); body.v += np.clip(dv, *(np.array([[-1], [1]]) * np.array([0.85, 0.6, 8.0]) * DT))
        else:
            while sent and sent[0][0] <= t: released = sent.popleft()[1]
            body.step(t, released)
        cs, sn = np.cos(body.q[2]), np.sin(body.q[2]); R = np.array([[cs, -sn], [sn, cs]])
        if free_now:
            for i, p in enumerate(people):
                g = float(hull_gap(body.q, np.asarray(p.position()))); 
                if g < gap[i]: gap[i] = g
                if g < 0 and (not contacts or contacts[-1][1] != i or t - contacts[-1][2] > 0.5): contacts.append([round(t, 2), i, t])
                elif g < 0: contacts[-1][2] = t
        if n % E.SCAN == 0:
            now = [(np.asarray(p.position()).copy(), p.velocity(t)) for p in people]
            eyes.look(t, body.q[:2], now)
            for i, (p, v) in enumerate(now): standing[i] = standing.get(i, t) if np.linalg.norm(v) < 0.05 else np.inf
            still = [p for i, (p, v) in enumerate(now) if t - standing[i] > 0.6]
            pts = [hall.solid[np.abs(hall.solid - body.q[:2]).max(1) < 1.6]]
            for p, _ in now:
                a = np.arctan2(*(body.q[:2] - p)[::-1]) + np.linspace(-1.3, 1.3, 40)
                pts.append(p + 0.22 * np.column_stack([np.cos(a), np.sin(a)]))
            views.append((t + E.SEEN, hall.view(t, body.q[:2], eyes.copy(), still), np.concatenate(pts)))
        while views and views[0][0] <= t: _, view, points = views.popleft()
        if view is None: continue
        if n % E.PLAN == 3:
            planner.update(t, hall, None, None, np.eye(4), body.q[:2], Report(t, task.id, nav.mode.value, nav.replan, nav.give_up))
            nav.accept(Guidance(t, np.eye(4), planner.goal, planner.path))
            q, M = body.ahead(t, 0.08), np.eye(4)
            M[:2, :2], M[:2, 3] = [[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]], q[:2]
            out, planned = nav.step(t, view, M, body.velocity(t), t + 0.08 - view.t, None, released, True), t
            if trace is not None:
                p, v = np.asarray(people[who].position()), people[who].velocity(t)
                trace.append(dict(t=t, q=body.q.copy(), v=body.v.copy(), cmd=out.command.copy(), rel=released.copy(), p=p.copy(), pv=v.copy(), g=float(hull_gap(body.q, p)), limit=out.speed_limit, mode=out.mode.value, free=free_now, stats=dict(nav.stats)))
            if out.mode in (Mode.ARRIVED, Mode.FAILED) and free_now: break
        near = (points - body.q[:2]) @ R
        x = SafetyInput(t, 0.05, 0.0, np.zeros(3) if out is None else out.command, np.inf if out is None else t - planned, velocity=body.velocity(t),
                        points_body=np.column_stack([near, np.full(len(near), 1.0)]), points_age=t - view.t)
        if gate.state.value in ("init", "ready"): gate.arm(t)
        o = gate.step(x)
        if not free_now: gate._last = released.copy(); sent.clear()
        else: sent.append((t + E.SENT - DT, o.command))
    return dict(seed=seed, before=before, noise=noise_seed, contacts=[c[:2] for c in contacts], gap=np.round(gap, 3).tolist(), who=who)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--seeds", type=int, default=6); ap.add_argument("--before", default="3.4,3.0,2.6,2.2,1.8"); ap.add_argument("--runs", default="1009,1014,1031,1033,1036,1038")
    ap.add_argument("--set", default=""); ap.add_argument("--trace", action="store_true"); ap.add_argument("--after", type=float, default=8.0); ap.add_argument("--name", default=""); ap.add_argument("--eyes", default="real")
    a = ap.parse_args(); EYES = KINDS[a.eyes]; befores = [float(b) for b in a.before.split(",")]; tot = [0, 0]; line = []
    for s in map(int, a.runs.split(",")):
        d = load(s); cells = []
        for b in befores:
            rr = [replay(s, b, k, make(a.set), a.after, d=d) for k in range(a.seeds)]
            hit = sum(bool([c for c in r["contacts"]]) for r in rr); g = [r["gap"][r["who"]] for r in rr]
            cells.append(f"{hit}/{len(rr)} {np.median(g):5.2f}"); tot[0] += hit; tot[1] += len(rr)
        line.append(f"{s}: " + " | ".join(cells))
    print(f"{a.name or a.set or 'baseline'} [tracker {a.eyes}]: contact runs {tot[0]}/{tot[1]}   [seconds before the recorded contact: {a.before}]  (hits/runs, median gap to the person)")
    for l in line: print("   " + l)
