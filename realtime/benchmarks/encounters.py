"""Encounters with people who do not give way, in the plane. About fifteen times faster than the full simulation.

    python -I -m realtime.benchmarks.encounters crossing|crowd|passage|conflict|returns [--runs 200 --first 0 --jobs 3 --out F.jsonl]

The local navigator, the route planner and the safety gate are the real ones. A response model, fitted to the simulated robot, takes
the place of the walking robot, and the filter of the tracker with noisy positions takes the place of the scans. Contact means that
the envelope of the robot and the person overlap. People walk on in any case. Good for comparing planners over hundreds of
encounters; what counts in the end is `closed_loop_batch`.

`crossing` is the hall of the full simulation: two people walk to and fro across the way, one walks in a circle. In `crowd` people
walk straight across an empty hall at different speeds; one in ten turns round on the way, one in ten stops for some seconds, but not
close to the robot. In `passage` they come along a corridor, from ahead or from behind, and all keep to the same side of it.
`conflict` is the hardest one: every eight seconds somebody comes from any side, at such a speed that the two would meet if the robot
walked on as it does. In `returns` they do the same, walk past, and turn round one to three seconds later.
"""
from __future__ import annotations

import argparse
import functools
import itertools
import json
import multiprocessing as mp
from collections import deque
from types import SimpleNamespace

import numpy as np

from realtime import _core
from realtime.navigation.navigator import GlobalPlanner, LocalNavigator, Mode, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance, LocalView, Report
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
from realtime.simulation.world import SCENES, Walker, World

DT = 0.02
SCAN, PLAN = 5, 5                   # steps between two scans, between two plans
SEEN, SENT = 0.05, 0.06             # age of a scan when it can be used, delay of a command until the robot reacts [s]
CELL, WINDOW = 0.05, 160


class Body:
    """The walking robot. Constants fitted to the simulated G1 (steps of the command between -0.3 and 0.6 m/s): it walks sideways and
    backwards slower than told, turns at once, and sways with every step."""

    def __init__(self, start, rng):
        self.q, self.v, self._phase = np.array(start, float), np.zeros(3), rng.uniform(0, 2 * np.pi)

    def step(self, t: float, command: np.ndarray) -> None:
        aim = command * [0.98 if command[0] > 0 else 0.90, 0.77, 1.08]
        d = (aim - self.v) * (1 - np.exp(-DT / np.array([0.33, 0.33, 0.06])))
        self.v += np.clip(d, *(np.array([[-1], [1]]) * np.array([0.85, 0.6, 8.0]) * DT))
        v = self.velocity(t)
        c, s = np.cos(self.q[2]), np.sin(self.q[2])
        self.q += DT * np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])

    def velocity(self, t: float) -> np.ndarray:
        return self.v + [0.0, 0.10 * np.sin(2 * np.pi * t / 0.8 + self._phase), 0.0]

    def ahead(self, t: float, dt: float) -> np.ndarray:
        """Pose after `dt` if the velocity stays the same: what the odometry predicts."""
        v, (x, y, yaw) = self.velocity(t), self.q
        a = yaw + 0.5 * dt * v[2]
        return np.array([x + dt * (np.cos(a) * v[0] - np.sin(a) * v[1]), y + dt * (np.sin(a) * v[0] + np.cos(a) * v[1]), yaw + dt * v[2]])


class Eyes:
    """The tracker of `local_map.cpp` for people whose positions are measured with some noise. Nobody is seen through a pillar."""

    def __init__(self, rng, pillars, noise: float = 0.025):
        self.c, self.rng, self.pillars, self.noise, self.tracks, self._ids = _core.LocalMapConfig(), rng, pillars, noise, [], itertools.count(1)

    def _predict(self, k, t):
        dt, q = t - k.t, self.c.track_accel ** 2
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        Q = np.kron(q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]]), np.eye(2))
        return F @ np.r_[k.position, k.velocity], F @ k.covariance @ F.T + Q

    def look(self, t: float, eye: np.ndarray, people: list) -> None:
        c, R, seen = self.c, np.eye(2) * self.c.track_noise ** 2, []
        for p, v in people:
            hidden = False
            for o in self.pillars:
                d = p - eye
                u = np.clip((o[:2] - eye) @ d / max(d @ d, 1e-9), 0, 1)
                hidden |= bool(np.linalg.norm(eye + u * d - o[:2]) < o[2])
            if not hidden and np.linalg.norm(v) > 0.05:
                seen.append(p + self.rng.normal(0, self.noise, 2))
        pairs = []
        for j, k in enumerate(self.tracks):
            x, P = self._predict(k, t)
            I = np.linalg.inv(P[:2, :2] + R)
            for i, z in enumerate(seen):
                e = z - x[:2]
                d2, n = float(e @ I @ e), float(np.linalg.norm(e))
                if n < c.association_gate and (d2 < 16 or n < 0.25):
                    pairs.append((d2, j, i))
        used, updated = set(), set()
        for d2, j, i in sorted(pairs):
            if i in used or j in updated:
                continue
            used.add(i), updated.add(j)
            k = self.tracks[j]
            if d2 > c.track_surprise:
                k.covariance[2:, 2:] += np.eye(2) * 0.25 * d2 / c.track_surprise
            x, P = self._predict(k, t)
            K = P[:, :2] @ np.linalg.inv(P[:2, :2] + R)
            x, P = x + K @ (seen[i] - x[:2]), P - K @ P[:2]
            k.position, k.velocity, k.covariance, k.t, k.hits = x[:2], x[2:], 0.5 * (P + P.T), t, k.hits + 1
            if k.hits >= c.confirm_hits and np.linalg.norm(k.velocity) >= c.moving_speed:
                k.fast = t
        self.tracks += [SimpleNamespace(position=z.copy(), velocity=np.zeros(2), covariance=np.diag([R[0, 0], R[0, 0], 1.0, 1.0]), t=t, hits=1, radius=0.21, fast=-np.inf, id=next(self._ids))
                        for i, z in enumerate(seen) if i not in used]
        self.tracks = [k for k in self.tracks if t - k.t <= (c.track_timeout if k.hits >= c.confirm_hits else 0.25)]
        for k in self.tracks:
            k.walks = t - k.fast < c.turning_time

    def copy(self) -> list:
        return [SimpleNamespace(**{**vars(k), "position": k.position.copy(), "velocity": k.velocity.copy(), "covariance": k.covariance.copy()}) for k in self.tracks]


class Hall:
    """Occupancy of a scene on a grid that never changes, with room around it for the window of the local map."""

    def __init__(self, box, pillars):
        x0, y0, x1, y1 = box
        self.pillars, m = pillars, 0.5 * WINDOW * CELL + 0.5
        self.origin = np.array([x0 - m, y0 - m])
        shape = np.ceil((np.array([y1 - y0, x1 - x0]) + 2 * m) / CELL).astype(int)
        y, x = ((np.arange(n) + 0.5) * CELL + o for n, o in zip(shape, self.origin[::-1]))
        self.x, self.y = np.meshgrid(x, y)
        inside = (self.x > x0) & (self.x < x1) & (self.y > y0) & (self.y < y1)
        wall = ~inside & (self.x > x0 - 0.1) & (self.x < x1 + 0.1) & (self.y > y0 - 0.1) & (self.y < y1 + 0.1)
        self.state = np.where(inside, 1, 0).astype(np.uint8)
        self.state[wall] = 2
        for px, py, r in pillars:
            self.state[np.hypot(self.x - px, self.y - py) < r] = 2
        self.esdf = np.maximum(0, (_core.distance_transform((self.state >= 2).astype(np.uint8)) - 0.5) * CELL).astype(np.float32)
        j, i = np.nonzero((self.state == 2) & (self.esdf <= 0))
        self.solid = np.column_stack([self.x[j, i], self.y[j, i]])
        self.cell = CELL

    make_patch = lambda self, *a, **k: None                     # what GlobalPlanner asks of a global map
    snapshot = lambda self, *a: (self.state, self.esdf, self.origin)

    def view(self, t: float, eye: np.ndarray, tracks: list, standing: list) -> LocalView:
        k = np.floor((eye - self.origin) / CELL).astype(int) - WINDOW // 2
        w = np.s_[k[1]:k[1] + WINDOW, k[0]:k[0] + WINDOW]
        state, esdf = self.state[w].copy(), self.esdf[w].copy()
        for p in standing:                                       # somebody who stands is part of the map
            d = np.hypot(self.x[w] - p[0], self.y[w] - p[1]) - 0.22
            state[d < 0], esdf = 2, np.minimum(esdf, np.maximum(d, 0)).astype(np.float32)
        return LocalView(t, state, None, esdf, self.origin + k * CELL, SimpleNamespace(cell=CELL, moving_speed=0.3), tracks, self._blind(eye))

    def _blind(self, eye: np.ndarray) -> np.ndarray:
        """Edges of the shadows of the pillars, where somebody may step out."""
        out = []
        for px, py, r in self.pillars:
            d = np.array([px, py]) - eye
            n = np.linalg.norm(d)
            if r < n < 3.0 + r:
                for side in (-1, 1):
                    a = np.arctan2(d[1], d[0]) + side * np.arcsin(r / n)
                    s = np.arange(np.sqrt(n * n - r * r) + 0.25, 3.0, 0.1)
                    out.append(eye + s[:, None] * [np.cos(a), np.sin(a)])
        return np.concatenate(out) if out else np.zeros((0, 2))


class Passer:
    """Somebody who walks straight from one place to another, again and again, and never looks out for the robot. `ways` draws the two
    ends. Only what nobody could be ready for is left out: people do not appear, turn round or start to walk close to the robot."""
    radius = 0.22

    def __init__(self, rng, ways, start: float, robot, fair: float = 3.0):
        self.rng, self.ways, self.fair, self._wait = rng, ways, fair, start
        self._new(np.asarray(robot[:2]))

    def _new(self, robot: np.ndarray) -> None:
        r = self.rng
        while True:
            a, b = (np.array(p, float) for p in self.ways(r))
            if np.linalg.norm(b - a) > 5.0 and np.linalg.norm(a - robot) > self.fair + 1.0:
                break
        self.p, self._from, self._to, self.speed, self._stop = a, a.copy(), b, float(np.clip(r.normal(1.1, 0.2), 0.6, 1.5)), 0.0
        self._change, self._at = r.choice(["", "turn", "stop"], p=[0.8, 0.1, 0.1]), r.uniform(0.25, 0.75) * np.linalg.norm(b - a)

    def advance(self, dt: float, now: float, robot) -> None:
        far = np.linalg.norm(self.p - robot) > self.fair
        if now < self._wait or now < self._stop or (self._stop and not far):
            return
        self._stop = 0.0
        d = self._to - self.p
        n = np.linalg.norm(d)
        if n < 0.05:
            self._wait = now + self.rng.uniform(0.0, 3.0)
            self._new(np.asarray(robot))
            return
        self.p = self.p + d / n * min(n, self.speed * dt)
        if self._change and far and np.linalg.norm(self.p - self._from) > self._at:
            if self._change == "turn":
                self._to = self._from.copy()
            else:
                self._stop = now + self.rng.uniform(1.5, 5.0)
            self._change = ""

    def position(self) -> np.ndarray:
        return self.p


class Meeter:
    """Somebody whose way leads to where the robot will be in some seconds. Comes from 3 m away or more, walks straight on in any case,
    and comes again, from somewhere else."""
    radius = 0.22

    def __init__(self, rng, start: float, every: float = 8.0):
        self.rng, self.every, self._next, self.times = rng, every, start, 0
        self.p, self.v, self._past = np.array([1e3, 1e3]), np.zeros(2), deque(maxlen=30)

    def advance(self, dt: float, now: float, robot) -> None:
        robot, r = np.array(robot[:2], float), self.rng
        self._past.append(robot)
        self.p = self.p + self.v * dt
        if now < self._next:
            return
        walk, start = (robot - self._past[0]) / (len(self._past) * dt), robot
        while not 3.0 < np.linalg.norm(start - robot) < 6.5:
            a, speed, after = r.uniform(-np.pi, np.pi), float(np.clip(r.normal(1.15, 0.2), 0.7, 1.6)), r.uniform(3.0, 5.0)
            u = np.array([np.cos(a), np.sin(a)])
            start = robot + walk * after - speed * after * u + r.uniform(-0.3, 0.3) * np.array([-u[1], u[0]])
        self.p, self.v, self._next, self.times = start, speed * u, now + self.every, self.times + 1

    def position(self) -> np.ndarray:
        return self.p


TURN = 1.0       # to turn round while walking takes this long in a hurry [s]; young adults at ease need 2.0 +- 0.3 s (PMC9737758)


def turned(t: float) -> tuple[float, float]:
    """Of somebody who began to turn round `t` seconds ago: how far he has got since then, in seconds of walking, and which part of his
    speed he has now."""
    return (0.0, 1.0) if t <= 0 else (t - t * t / TURN, 1.0 - 2.0 * t / TURN) if t < TURN else (TURN - t, -1.0)


class Returner(Meeter):
    """Walks past like the others and turns round 0.8 to 3 s later: back along the way that is free now."""

    def __init__(self, rng, start: float, every: float = 12.0):
        super().__init__(rng, start, every)
        self._turn, self._way = np.inf, self.v

    def advance(self, dt: float, now: float, robot) -> None:
        times, away = self.times, (self.p - np.array(robot[:2], float)) @ self.v > 0
        super().advance(dt, now, robot)
        if self.times > times:
            self._turn, self._way = np.inf, self.v
        elif self._turn == np.inf and away:
            self._turn = now + self.rng.uniform(0.8, 3.0)
        self.v = self._way * turned(now - self._turn)[1]


def across(box):
    """Ways of a crowd: from one side of the hall to another."""
    x0, y0, x1, y1 = np.array(box, float) + [0.4, 0.4, -0.4, -0.4]
    side = [lambda r: (x0, r.uniform(y0, y1)), lambda r: (x1, r.uniform(y0, y1)), lambda r: (r.uniform(x0, x1), y0), lambda r: (r.uniform(x0, x1), y1)]
    return lambda r: [side[k](r) for k in r.choice(4, 2, replace=False)]


def along(x0, x1, y):
    """Ways of a passage: along it in one direction or the other, always close to the same wall."""
    def ways(r):
        a, b = (x0, y + r.normal(0, 0.04)), (x1, y + r.normal(0, 0.04))
        return (a, b) if r.random() < 0.5 else (b, a)
    return ways


@functools.lru_cache
def _starts(scene: str, n: int) -> list:
    from .closed_loop_batch import start_poses

    return start_poses(scene, n)


def scenario(name: str, seed: int):
    """Hall, people, start and goal of one run. The start poses are those of `closed_loop_batch`."""
    rng = np.random.default_rng([seed, 7])
    if name == "crowd":
        box = (-2.0, -5.0, 12.0, 5.0)
        start = (rng.uniform(-1.0, 1.0), rng.uniform(-3.5, 3.5), rng.uniform(-np.pi, np.pi))
        return Hall(box, []), [Passer(rng, across(box), 5.0 + 1.5 * k, start) for k in range(4)], start, (10.5, rng.uniform(-3.0, 3.0))
    if name == "passage":
        half, side = 0.5 * rng.uniform(1.8, 2.6), rng.choice([-1, 1])
        start = (rng.uniform(-1.0, 1.0), rng.uniform(-0.3, 0.3), rng.uniform(-np.pi, np.pi))
        return Hall((-7.0, -half, 21.0, half), []), [Passer(rng, along(-6.4, 20.4, side * (half - 0.45)), 5.0 + 5.0 * k, start) for k in range(3)], start, (14.0, 0.0)
    if name in ("conflict", "returns"):                          # a hall so wide that nobody walks through its walls close to the robot
        start = (0.0, rng.uniform(-1.0, 1.0), rng.uniform(-0.5, 0.5))
        return Hall((-4.0, -7.0, 24.0, 7.0), []), [(Meeter if name == "conflict" else Returner)(rng, 8.0)], start, (20.0, rng.uniform(-1.0, 1.0))
    w: World = SCENES[name]()
    return Hall((-2.0, -5.0, 12.0, 5.0), [(x, y, 0.25) for x in (3.0, 7.0) for y in (3.2, -3.2)]), w.walkers, _starts(name, 1000 * (seed // 1000 + 1))[seed], w.goal[:2]


def run(name: str, seed: int, config=None, begin: float = 5.6, max_time: float = 90.0, trace: list | None = None) -> dict:
    """One run. The robot stands at first, sees people from `begin` on and may walk 0.6 s later, like in the full simulation."""
    rng = np.random.default_rng([seed, 1])
    hall, people, start, goal = scenario(name, seed)
    c = config() if config else NavigatorConfig()
    body, eyes, nav, planner, gate = Body(start, rng), Eyes(rng, hall.pillars), LocalNavigator(c), GlobalPlanner(c), SafetySupervisor()
    task, discs = planner.go_to(goal), np.array([(d.x, d.y, d.r) for d in c.local.footprint])
    view, out, planned, released, views, sent = None, None, 0.0, np.zeros(3), deque(), deque()
    contacts, gaps, standing, last, length, t, gap, past = [], [], {}, body.q[:2].copy(), 0.0, 0.0, np.inf, deque(maxlen=int(0.5 / DT))
    for n in range(int(max_time / DT)):
        t = n * DT
        before = [np.asarray(w.position()).copy() for w in people]
        for w in people:
            w.advance(DT, t, body.q[:2])
        now = [(np.asarray(w.position()).copy(), (np.asarray(w.position()) - b) / DT) for w, b in zip(people, before)]
        while sent and sent[0][0] <= t:
            released = sent.popleft()[1]
        body.step(t, released)
        past.append(body.q[:2].copy())
        length, last = length + float(np.linalg.norm(body.q[:2] - last)), body.q[:2].copy()
        cs, sn = np.cos(body.q[2]), np.sin(body.q[2])
        R = np.array([[cs, -sn], [sn, cs]])
        for i, (w, (p, _)) in enumerate(zip(people, now)):
            near = float((np.linalg.norm(body.q[:2] + discs[:, :2] @ R.T - p, axis=1) - discs[:, 2]).min()) - w.radius
            gap = min(gap, near)
            if isinstance(w, Meeter):
                gaps += [np.inf] * (w.times - len(gaps))
                if gaps:
                    gaps[-1] = min(gaps[-1], near)
            if near < 0:
                if contacts and contacts[-1]["who"] == i and t - contacts[-1]["until"] < 0.5:
                    contacts[-1]["until"] = round(t, 2)
                else:
                    v, d = (body.q[:2] - past[0]) / max(len(past) * DT, DT), p - body.q[:2]
                    contacts.append({"t": round(t, 2), "until": round(t, 2), "who": i, "approach": round(float(v @ d / np.linalg.norm(d)), 2), "allowed": gate.state.value == "active"})
        if t < begin:
            continue
        if n % SCAN == 0:
            eyes.look(t, body.q[:2], now)
            for i, (p, v) in enumerate(now):
                standing[i] = min(standing.get(i, t), t) if np.linalg.norm(v) < 0.05 else np.inf      # since when
            still = [p for i, (p, v) in enumerate(now) if t - standing[i] > 0.6 or standing[i] == begin]
            pts = [hall.solid[np.abs(hall.solid - body.q[:2]).max(1) < 1.6]]
            for p, _ in now:
                a = np.arctan2(*(body.q[:2] - p)[::-1]) + np.linspace(-1.3, 1.3, 40)
                pts.append(p + 0.22 * np.column_stack([np.cos(a), np.sin(a)]))
            views.append((t + SEEN, hall.view(t, body.q[:2], eyes.copy(), still), np.concatenate(pts)))
        while views and views[0][0] <= t:
            _, view, points = views.popleft()
        if view is None:
            continue
        if n % PLAN == 3:
            planner.update(t, hall, None, None, np.eye(4), body.q[:2], Report(t, task.id, nav.mode.value, nav.replan, nav.give_up))
            nav.accept(Guidance(t, np.eye(4), planner.goal, planner.path))
            q, T = body.ahead(t, 0.08), np.eye(4)
            T[:2, :2], T[:2, 3] = [[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]], q[:2]
            out, planned = nav.step(t, view, T, body.velocity(t), t + 0.08 - view.t, None, sent[-1][1] if sent else released, gate.state.value == "active"), t
            if trace is not None:
                trace.append(dict(t=t, q=body.q.copy(), v=body.velocity(t), out=out, people=now, tracks=view.tracks, stats=dict(nav.stats)))
            if out.mode in (Mode.ARRIVED, Mode.FAILED):
                break
        near = (points - body.q[:2]) @ R
        x = SafetyInput(t, 0.05, 0.0, np.zeros(3) if out is None else out.command, np.inf if out is None else t - planned, velocity=body.velocity(t),
                        points_body=np.column_stack([near, np.full(len(near), 1.0)]), points_age=t - view.t)
        if gate.state.value in ("init", "ready"):
            gate.arm(t)
        sent.append((t + SENT - DT, gate.step(x).command))
    return {"scene": name, "seed": seed, **({"meetings": np.round(gaps, 3).tolist()} if gaps else {}), "mode": nav.mode.value, "time_s": round(t, 1), "path_m": round(length, 2), "contacts": contacts, "gap_m": round(gap, 3),
            "events": [e for _, e in gate.events if "latched" in e]}


def summary(rows: list[dict]) -> dict:
    """Contacts before the robot was allowed to move say nothing about the planner and are counted apart."""
    ok = [r for r in rows if r["mode"] == "arrived"]
    met = [[c for c in r["contacts"] if c["allowed"]] for r in rows]
    t = np.array([r["time_s"] for r in ok] or [np.nan])
    low = [g for r in rows for g in r.get("meetings", [])]       # smallest gap of every meeting
    return {"runs": len(rows), **({"meetings": len(low), "closer_than_10_cm": sum(g < 0.1 for g in low), "gap_m_p50": round(float(np.median(low)), 2)} if low else {}), "arrived": len(ok), "contact_runs": sum(bool(m) for m in met), "contacts": sum(len(m) for m in met), "robot_walked_into": sum(any(c["approach"] > 0.1 for c in m) for m in met),
            "before_it_could_move": sum(not c["allowed"] for r in rows for c in r["contacts"]), "time_s_p50_p95": [round(float(v), 1) for v in np.percentile(t, [50, 95])],
            "path_m_p50": round(float(np.median([r["path_m"] for r in ok] or [np.nan])), 1)}


def _one(job):
    return run(*job)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scene", choices=["crossing", "crowd", "passage", "conflict", "returns"])
    ap.add_argument("--runs", type=int, default=200)
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    rows = []
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        for r in pool.imap(_one, [(a.scene, a.first + k) for k in range(a.runs)]):
            rows.append(r)
            if a.out:
                with open(a.out, "a") as f:
                    f.write(json.dumps(r) + "\n")
    print(json.dumps({"scene": a.scene, "first": a.first, **summary(rows)}))


if __name__ == "__main__":
    main()
