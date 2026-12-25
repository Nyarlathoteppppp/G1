"""Finding 11 with free-running cameras: random phases, scans at 10 Hz, cameras at 15 Hz, background every 0.2 s, detector latency 0.3 to 1 s. The detector never makes a mistake."""
import dataclasses
from collections import Counter
from types import SimpleNamespace

import numpy as np

from realtime.geometry import inv, make, matrix_to_quat, rot, transform
from realtime.runtime.messages import Report, ScanPacket
from realtime.semantic_memory.depth import render_view
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task, found


class Eyes:
    def __init__(self, clock, thing, latency):
        self.clock, self.thing, self.latency, self.sent, self.log = clock, thing, latency, None, []

    busy = property(lambda self: self.sent is not None)

    def submit(self, image, t, phrases):
        name, T, K = self.view
        q = transform(inv(T), self.thing[None])[0]
        see, box = q[2] > 0.3, None
        if see:
            u, w = K[0, 0] * q[0] / q[2] + K[0, 2], K[1, 1] * q[1] / q[2] + K[1, 2]
            see, box = 20 < u < 620 and 20 < w < 460, [u - 20, w - 25, u + 20, w + 25]
        self.sent = (t, self.clock.t, see, box)
        self.log.append((name, bool(see)))
        return True

    def poll(self):
        if self.sent is None or self.clock.t < self.sent[1] + self.latency:
            return None
        (t, _, see, box), self.sent = self.sent, None
        return t, found("cup", boxes=[box]) if see else found(), {"cup": word_vector("cup")}


def trial(run, second, latency, rng):
    k = Task(run, [("cup", CUP, 6)])
    m = k.m
    k.go(1.0)
    goal, last = m.planner.goal, m.packet
    T = inv(m.backend.T_map_odom) @ make(rot("z", goal.yaw), [*goal.position, m.T_map_body()[2, 3]]) @ inv(last.T_imu_body)
    clock = SimpleNamespace(t=k.t)
    eyes = Eyes(clock, transform(inv(m.backend.T_map_odom), np.array([CUP], float))[0], latency)
    m.semantics.detector = eyes
    front = named_camera("forward", (640, 480))
    X = np.asarray(last.T_imu_body, float)
    rear = dataclasses.replace(front, name="rear", T_imu_cam=X @ make(rot("z", np.pi)) @ inv(X) @ front.T_imu_cam)
    cams = [front, rear] if second else [front]
    inner = m.semantics.on_image

    def hook(cam, image, t, T_odom_cam, rate):
        if not eyes.busy:
            v = render_view(image, cam, T_odom_cam, m.semantics.cfg.view, t)
            eyes.view = ("rear" if cam is rear else "front", v.T_ref_view, v.K)
        return inner(cam, image, t, T_odom_cam, rate)
    m.semantics.on_image = hook
    cup = np.array(CUP, float) + 0.12 * np.random.default_rng(0).uniform(-1, 1, (400, 3))
    points = np.concatenate([transform(inv(m.backend.T_map_odom @ T), cup).astype(np.float32), transform(inv(T) @ last.T_odom_imu, last.points).astype(np.float32)])
    image, row = np.full((480, 640, 3), 120, np.uint8), np.array([0, *matrix_to_quat(T[:3, :3]), *T[:3, 3], 0, 0, 0, 0, 0, 0], float)
    t0, end = k.t, k.t + 25
    events = [(t, 0, None) for t in np.arange(t0 + rng.uniform(0, 0.1), end, 0.1)] + [(t, 1, None) for t in np.arange(t0 + rng.uniform(0, 0.2), end, 0.2)]
    for c in range(len(cams)):
        events += [(t, 2, c) for t in np.arange(t0 + rng.uniform(0, 1 / 15), end, 1 / 15)]
    for t, kind, c in sorted(events, key=lambda e: e[:2]):
        if k.s.done or k.s.ruled_out:
            break
        clock.t = float(t)
        if kind == 0:
            track = np.repeat(row[None], 11, 0)
            track[:, 0] = np.linspace(t - 0.15, t - 0.05, 11)
            m.on_packet(ScanPacket(**{**last.__dict__, "t": float(t - 0.05), "trajectory": track, "T_odom_imu": T, "points": points, "moving": last.moving[:0], "cleared": last.cleared[:0]}))
        elif kind == 1:
            m.report = Report(clock.t, m.planner.goal.id if m.planner.goal is not None else 0, "arrived")
            m.background(clock.t)
        else:
            m.offer_image(c, cams[c], image, float(t - 0.04))
    return k.s, eyes


def test_free_running(run):
    rng = np.random.default_rng(0)
    for second in (False, True):
        out, share = Counter(), []
        for n in range(24 if second else 6):
            s, eyes = trial(run, second, rng.uniform(0.3, 1.0), rng)
            out["found" if s.state.value == "found" else s.ruled_out[0][2].split(",")[0] if s.ruled_out else s.state.value] += 1
            share.append(np.mean([q[0] == "rear" for q in eyes.log]))
        print(f"\n{'front and rear camera' if second else 'front camera only'}: {dict(out)}; share of the pictures from the rear camera {np.round(np.sort(share), 2).tolist()}")
