"""Closed loop with a planar robot body (response model of encounters.py) but REAL perception: simulated MID-360 scans -> LocalMap (tracker,
obstacles, blind edges) -> LocalNavigator + GlobalPlanner on the real GlobalGrid -> SafetySupervisor on the raw returns."""
import sys, time, json, functools
from collections import deque
import numpy as np
from realtime import _core
from realtime.benchmarks.encounters import Body, DT
from realtime.config import g1
from realtime.geometry import make, rot, inv
from realtime.mapping.global_grid import GlobalGrid
from realtime.navigation.navigator import GlobalPlanner, LocalNavigator, Mode, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance, LocalView, Report
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
from realtime.simulation.sensors import Mid360
from realtime.simulation.synthetic import _Track
from realtime.simulation.world import World

SEEN, SENT = 0.05, 0.06
T_BODY_IMU, T_IMU_LIDAR = np.asarray(g1.T_BODY_IMU), np.asarray(g1.T_IMU_LIDAR)


class Man:
    """Somebody whose position is a function of time and, if wanted, of the robot. `move(self, dt, now, robot)` changes self.p."""
    radius, height = 0.22, 1.70

    def __init__(self, p, move):
        self.p, self.move, self.v, self.mem = np.array(p, float), move, np.zeros(2), {}

    def advance(self, dt, now, robot):
        old = self.p.copy()
        self.move(self, dt, now, np.asarray(robot[:2], float))
        self.v = (self.p - old) / dt

    position = lambda self: self.p
    velocity = lambda self, now=0: self.v


def route(points, speed, start=0.0, stops=(), loop=False):
    """Along a polyline. stops: (way done [m], seconds)."""
    r = np.array(points, float)
    if loop:
        r = np.vstack([r, r[:1]])
    l = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(r, axis=0), axis=1))])

    def move(m, dt, now, robot):
        s, left, until = m.mem.get("s", 0.0), m.mem.get("left", list(stops)), m.mem.get("until", -1.0)
        if now >= start and now >= until:
            s += speed * dt
            if left and s >= left[0][0]:
                until, left = now + left[0][1], left[1:]
            if loop:
                s %= l[-1]
        m.mem.update(s=s, left=left, until=until)
        m.p = np.array([np.interp(s, l, r[:, k]) for k in (0, 1)])
    return Man(r[0], move)


def run(world, goal, start=(0.0, 0.0, 0.0), goal_yaw=None, seed=0, max_time=60.0, free_at=1.6, config=None, trace=None, hook=None, stop_at_contact=False):
    rng = np.random.default_rng([seed, 5])
    c = config or NavigatorConfig()
    cc = g1.core_config()
    body, lidar, local = Body(start, rng), Mid360(np.random.default_rng(seed)), _core.LocalMap(cc.local_map)
    scene, ids = world.scene()
    nav, planner, gate, grid = LocalNavigator(c), GlobalPlanner(c), SafetySupervisor(), GlobalGrid()
    task = planner.go_to(np.array(goal, float), goal_yaw)
    discs = np.array([(d.x, d.y, d.r) for d in c.local.footprint])
    local.assume_free(start[0], start[1], 1.0, 0.0)
    view, pts, out, planned, released, views, sent = None, None, None, 0.0, np.zeros(3), deque(), deque()
    contacts, gap, stand, longest, since, past, last, length = [], np.inf, 0.0, 0.0, None, deque(maxlen=int(0.5 / DT)), body.q[:2].copy(), 0.0
    kf, nkf, ms, modes, vgate, recov = None, 0, [], [], [], 0
    for n in range(1, int(max_time / DT)):
        t = n * DT
        for w in world.walkers:
            w.advance(DT, t, body.q[:2])
        while sent and sent[0][0] <= t:
            released = sent.popleft()[1]
        body.step(t, released)
        past.append(body.q[:2].copy())
        length, last = length + float(np.linalg.norm(body.q[:2] - last)), body.q[:2].copy()
        cs, sn = np.cos(body.q[2]), np.sin(body.q[2])
        R = np.array([[cs, -sn], [sn, cs]])
        for i, w in enumerate(world.walkers):
            near = float((np.linalg.norm(body.q[:2] + discs[:, :2] @ R.T - w.p, axis=1) - discs[:, 2]).min()) - w.radius
            gap = min(gap, near)
            if near < 0:
                if contacts and contacts[-1]["who"] == i and t - contacts[-1]["until"] < 0.5:
                    contacts[-1]["until"] = round(t, 2); contacts[-1]["deepest"] = round(min(contacts[-1]["deepest"], near), 3)
                else:
                    v, d = (body.q[:2] - past[0]) / max(len(past) * DT, DT), w.p - body.q[:2]
                    u = d / np.linalg.norm(d)
                    contacts.append({"t": round(t, 2), "until": round(t, 2), "who": i, "approach": round(float(v @ u), 2), "his_approach": round(float(-w.v @ u), 2), "deepest": round(near, 3),
                                     "robot": body.q.round(2).tolist(), "man": w.p.round(2).tolist(), "allowed": gate.state.value == "active", "mode": nav.mode.value})
        clear = min(world.clearance(np.r_[body.q[:2] + R @ d[:2], 0.0]) - d[2] for d in discs) if n % 10 == 0 else np.inf
        if clear < 0 and (not contacts or contacts[-1]["who"] != "wall"):
            contacts.append({"t": round(t, 2), "until": round(t, 2), "who": "wall", "approach": 0.0, "deepest": round(clear, 3), "robot": body.q.round(2).tolist(), "man": None, "allowed": True, "his_approach": 0, "mode": nav.mode.value})
        if n % 5 == 0:                                                     # a scan
            T = make(rot("z", body.q[2]), [*body.q[:2], 0.75]) @ T_BODY_IMU
            still = _Track(-1.0, 1e4, np.repeat(T[None, :3, :3], 3, 0), np.repeat(T[None, :3, 3], 3, 0))
            for i, w in zip(ids, world.walkers):
                scene.move(i, np.array([*w.position(), w.height / 2], np.float32), np.eye(3, dtype=np.float32))
            scan = lidar.scan(scene, still, t)
            X = T @ T_IMU_LIDAR
            xyz = (scan.xyz @ X[:3, :3].T + X[:3, 3]).astype(np.float32)
            local.update(t, xyz, X[:3, 3], np.array([*body.q[:2], 0.0]))
            v = LocalView.of(t, local)
            if kf is None or np.linalg.norm(T[:2, 3] - kf[:2, 3]) > 1.0 or np.arccos(np.clip((np.trace(kf[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)) > 0.6:
                if kf is not None:
                    grid.add(grid.make_patch(nkf, v, T), T); nkf += 1
                kf = T
            close = xyz[(np.abs(xyz[:, :2] - body.q[:2]) < 2.5).all(1) & (xyz[:, 2] > 0.08)]
            views.append((t + SEEN, v, close, T))
        while views and views[0][0] <= t:
            _, view, pts, Tv = views.popleft()
        if view is None:
            continue
        if n % 5 == 3:
            if n % 25 == 3 or planner.path is None:
                planner.update(t, grid, view, Tv, np.eye(4), body.q[:2], Report(t, task.id, nav.mode.value, nav.replan, nav.give_up))
            nav.accept(Guidance(t, np.eye(4), planner.goal, planner.path))
            q = body.ahead(t, 0.08)
            before = nav._recoveries
            out, planned = nav.step(t, view, make(rot("z", q[2]), [*q[:2], 0.0]), body.velocity(t), t + 0.08 - view.t, None, released, gate.state.value == "active"), t
            recov += nav._recoveries > before
            ms.append(nav.stats.get("local_ms", 0.0))
            if not modes or modes[-1][1] != out.mode.value:
                modes.append((round(t, 1), out.mode.value))
            if trace is not None:
                trace.append(dict(t=t, q=body.q.copy(), v=body.velocity(t), cmd=np.array(out.command), rel=released.copy(), note=out.note, mode=out.mode.value, limit=out.speed_limit, why=vgate[-1] if vgate else (),
                                  men=[(w.p.copy(), w.v.copy()) for w in world.walkers], tracks=[(k.id, np.array(k.position), np.array(k.velocity), k.radius, k.hits, k.walks) for k in view.tracks]))
            if hook:
                hook(t, body, view, nav, out)
            if out.mode in (Mode.ARRIVED, Mode.FAILED):
                break
            if stop_at_contact and any(k["allowed"] for k in contacts):
                break
        d = pts[:, :2] - body.q[:2]
        near = d @ R
        x = SafetyInput(t, 0.05, 0.0, np.zeros(3) if out is None else out.command, np.inf if out is None else t - planned, velocity=body.velocity(t),
                        points_body=np.column_stack([near, pts[:, 2]]), points_age=t - view.t)
        if gate.state.value in ("init", "ready") and t >= free_at:
            gate.arm(t)
        s = gate.step(x)
        vgate[:] = [s.reasons]
        sent.append((t + SENT - DT, s.command))
        if gate.state.value == "active":
            if np.abs(released[:2]).max() < 0.05:
                stand += DT
                since = t if since is None else since
                longest = max(longest, t - since)
            else:
                since = None
    return {"mode": nav.mode.value, "time_s": round(t, 1), "path_m": round(length, 1), "gap_m": round(gap, 2), "stood_s": round(stand, 1), "longest_stand_s": round(longest, 1), "recoveries": recov,
            "contacts": [k for k in contacts if k["allowed"]], "before_release": sum(not k["allowed"] for k in contacts), "latched": [e for _, e in gate.events if "latched" in e],
            "local_ms_p50_p99": [round(float(np.percentile(ms, p)), 1) for p in (50, 99)] if ms else None, "modes": modes if len(modes) < 14 else modes[:6] + ["..."] + modes[-5:]}


def room(x0, y0, x1, y1, *walls, pillars=(), name="room") -> World:
    w = World(name=name).floor(x0 - 1, y0 - 1, x1 + 1, y1 + 1).wall(x0, y0, x1, y0).wall(x0, y1, x1, y1).wall(x0, y0, x0, y1).wall(x1, y0, x1, y1)
    for a in walls:
        w.wall(*a)
    for x, y, r in pillars:
        w.cylinder(x, y, 0, r, 2.7)
    return w


def show(name, r, brief=True):
    c = " | ".join(f"t={k['t']}-{k['until']} who={k['who']} robot->him {k['approach']:+.2f} him->robot {k['his_approach']:+.2f} depth {k['deepest']} at {k['robot']} mode {k['mode']}" for k in r["contacts"])
    print(f"{name:46s} {r['mode']:8s} time {r['time_s']:5.1f} path {r['path_m']:4.1f} gap {r['gap_m']:5.2f} stood {r['stood_s']:4.1f} (longest {r['longest_stand_s']:4.1f}) recov {r['recoveries']} {'CONTACT ' + c if c else ''}{' LATCH ' + str(r['latched']) if r['latched'] else ''}", flush=True)
