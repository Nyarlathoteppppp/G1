"""Findings 10, 11, the new session in ASKING of finding 0, and candidates C and D. Real MapServer, Semantics, ObjectSearch and ObjectMap."""
import dataclasses
from types import SimpleNamespace

import numpy as np

from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Report, ScanPacket
from realtime.runtime.search import SearchState
from realtime.semantic_memory.objects import Located, ObjectMap
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import SimDetector, word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, K, R_WORLD_CAM, Task, at, found, patches
from realtime.vision.open_vocabulary import EMBED, Detections


def show(s, title):
    print(f"\n--- {title}: {s.state.value}; things {[(int(i), p.round(2).tolist()) for i, p in zip(s.map.things.id, s.map.things.position)]}, refused {s.map.things.refused}")
    for row in s.log:
        print("   ", row)


# ---- 10
def test_10_join():
    print()
    for d in (0.55, 0.65, 0.75, 0.85):
        a = ObjectMap()
        for k in range(10):
            a.add(float(k), found("chair", "chair"), [at(2.0, 0.0), at(2.0, d)], 0)
        before = len(a), a.position[:, 1].round(2).tolist()
        b = ObjectMap()                                     # nothing seen yet in the running session
        b.join(a, 0)
        c = ObjectMap()                                     # one of them seen already
        c.add(0.0, found("chair", "chair"), [at(2.0, 0.0), at(2.0, d)], 0)
        c.join(a, 0)
        print(f"   two chairs (0.3 m) {d} m apart: in the stored map {before}; joined into an empty map {len(b), b.position[:, 1].round(2).tolist(), b.views.tolist()}; into a map that has both {len(c), c.position[:, 1].round(2).tolist(), c.views.tolist()}")
    # end to end: MapServer.join, then a search for the one that has been dropped
    a = ObjectMap()
    for k in range(5):
        a.add(float(k), found("chair", "chair"), [at(2.0, 0.0), at(2.0, 0.65)], 0)
    a.refused.add((int(a.id[0]), "my chair"))
    b = ObjectMap()
    b.join(a, 0)
    print("   refusal of the first one:", a.refused, "->", b.refused, "and the only entry left stands for both:", b.position.round(2).tolist())


# ---- new session while the search asks
def test_0b_new_session(run):
    k = Task(run, [])
    k.m.semantics.texts.clear()                             # the detector has not answered yet
    assert k.s.state is SearchState.ASKING
    k.go(1.0)
    print("\nbefore:", k.s.state.value, k.m.planner.goal)
    session = k.m.packet.session
    for p in run[1][:30]:                                   # control has started again: other session
        k.m.on_packet(ScanPacket(**{**p.__dict__, "session": session + 1}))
    print("after the packets of the new session:", k.s.state.value, k.m.planner.goal)
    for _ in range(14):
        k.t += 0.5
        k.m.report = Report(k.t, 0, "idle")
        k.m.background(k.t)
        if k.m.planner.goal is not None:
            break
    print("then:", k.s.state.value, "goal", k.m.planner.goal and (k.m.planner.goal.id, k.m.planner.goal.phrase if hasattr(k.m.planner.goal, "phrase") else ""), k.s.log)
    # for comparison: the same in any other state
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0)
    print("comparison, state before:", k.s.state.value)
    for p in run[1][:30]:
        k.m.on_packet(ScanPacket(**{**p.__dict__, "session": session + 1}))
    k.t += 0.5
    k.m.background(k.t)
    print("after a new session:", k.s.state.value)


# ---- 11
class Eyes:
    """A detector with a latency of 0.4 s that recognises the cup in every picture in which its place is inside the picture (true pose, no occlusion)."""
    def __init__(self, clock, thing):
        self.clock, self.thing, self.sent, self.log = clock, np.asarray(thing, float), None, []

    busy = property(lambda self: self.sent is not None)

    def submit(self, image, t, phrases):
        v = self.view
        q = transform(inv(v[1]), self.thing[None])[0]
        see = q[2] > 0.3
        if see:
            u, w = v[2][0, 0] * q[0] / q[2] + v[2][0, 2], v[2][1, 1] * q[1] / q[2] + v[2][1, 2]
            see = 20 < u < 620 and 20 < w < 460
        self.sent = (t, self.clock.t, see, None if not see else [u - 20, w - 25, u + 20, w + 25])
        self.log.append((round(t, 2), v[0], bool(see)))
        return True

    def poll(self):
        if self.sent is None or self.clock.t < self.sent[1] + 0.4:
            return None
        (t, _, see, box), self.sent = self.sent, None
        return t, found("cup", boxes=[box]) if see else found(), {"cup": word_vector("cup")}


def test_11_two_cameras(run):
    """The robot stands in front of the cup. One camera looks at it, the other one backwards. Everything but the detector is real; the detector never makes a mistake."""
    from realtime.geometry import matrix_to_quat
    from realtime.semantic_memory.depth import render_view
    for name, order in (("front camera only", ("front",)), ("front and rear camera", ("front", "rear")), ("rear and front camera", ("rear", "front"))):
        k = Task(run, [("cup", CUP, 6)])
        m = k.m
        k.go(1.0)
        goal, last = m.planner.goal, m.packet
        # From here on the packets say that the robot stands at the goal.
        T_map_body = make(rot("z", goal.yaw), [*goal.position, m.T_map_body()[2, 3]])
        T = inv(m.backend.T_map_odom) @ T_map_body @ inv(last.T_imu_body)
        clock = SimpleNamespace(t=k.t)
        eyes = Eyes(clock, transform(inv(m.backend.T_map_odom), np.array([CUP], float))[0])
        m.semantics.detector = eyes
        front = named_camera("forward", (640, 480))
        X = np.asarray(last.T_imu_body, float)
        rear = dataclasses.replace(front, name="rear", T_imu_cam=X @ make(rot("z", np.pi)) @ inv(X) @ front.T_imu_cam)
        cams = [front if n == "front" else rear for n in order]
        inner = m.semantics.on_image

        def hook(cam, image, t, T_odom_cam, rate):
            v = render_view(image, cam, T_odom_cam, m.semantics.cfg.view, t)
            eyes.view = ("rear" if cam is rear else "front", v.T_ref_view, v.K)
            return inner(cam, image, t, T_odom_cam, rate)
        m.semantics.on_image = hook
        cup = np.array(CUP, float) + 0.12 * np.random.default_rng(0).uniform(-1, 1, (400, 3))
        pts = transform(inv(m.backend.T_map_odom @ T), cup).astype(np.float32)
        old = transform(inv(T) @ last.T_odom_imu, last.points).astype(np.float32)
        points, image, t0, n = np.concatenate([pts, old]), np.full((480, 640, 3), 120, np.uint8), k.t, 0
        row = np.array([0, *matrix_to_quat(T[:3, :3]), *T[:3, 3], 0, 0, 0, 0, 0, 0], float)
        while clock.t < t0 + 30 and not k.s.done and not k.s.ruled_out:
            clock.t = round(clock.t + 0.1, 3)
            track = np.repeat(row[None], 11, 0)
            track[:, 0] = np.linspace(clock.t - 0.15, clock.t - 0.05, 11)
            m.on_packet(ScanPacket(**{**last.__dict__, "t": clock.t - 0.05, "trajectory": track, "T_odom_imu": T, "points": points, "moving": last.moving[:0], "cleared": last.cleared[:0]}))
            for c, cam in enumerate(cams):
                m.offer_image(c, cam, image, clock.t - 0.06 - 0.02 * c)
            n += 1
            if n % 2 == 0:
                m.report = Report(clock.t, m.planner.goal.id if m.planner.goal is not None else 0, "arrived")
                m.background(clock.t)
        print(f"\n{name}: {k.s.state.value} after {clock.t - t0:.1f} s; pictures", [(q[1], "cup" if q[2] else "-") for q in eyes.log])
        show(k.s, "log")


# ---- D
def test_D_missing_although_recognised():
    m, T = ObjectMap(), make(R_WORLD_CAM)
    a = found("cup")
    i = m.add(0.0, a, [at(3, 0, 0, size=0.08, distance=6.0)], 0)
    for k in range(4):
        ids = m.add(1.0 + k, found("cup", boxes=[[150, 110, 170, 130]]), [None], 0)       # recognised, but no depth in its box
        m.note_missing(ids, patches(6.0), 16, K, T)
    print("\nrecognised in 4 pictures at the right place of the picture, without depth of its own -> misses", m.misses.tolist(), "missing", m.missing.tolist(), "query without missing ones:", m.query(word_vector("cup"), missing=False))


# ---- C
def test_C_doubtful(run):
    k = Task(run, [("cup", (9.0, 4.9, 0.0), 4)])                                  # its surroundings are not mapped yet
    v = 0.485 * word_vector("cup") + np.sqrt(1 - 0.485 ** 2) * word_vector("vase")
    v = (v / np.linalg.norm(v)).astype(np.float32)
    for n in range(3):
        k.m.things.add(k.t - 5 + n, Detections(np.zeros((1, 4)), np.full(1, 0.5), v[None], np.full(1, SimDetector.shift), np.full(1, SimDetector.scale)), [at(*CUP)], 0)
    print("\nscores", k.m.things.scores(word_vector("cup")).round(2).tolist())
    k.go(1.0)
    k.go(0.5, "arrived")
    show(k.s, "arrived at the place from which the right thing can be seen better")
