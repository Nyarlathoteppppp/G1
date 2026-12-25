"""A box that is located at the door frame: what happens when the robot goes there to check it? Static poses, perfect boxes, office scene.
For every wrong place the standing place comes from `resolve`, then four pictures are taken from there and judged like `ObjectSearch._check` does."""
import sys
import time
from types import SimpleNamespace

import numpy as np

from realtime import _core
from realtime.config import g1
from realtime.geometry import make, rot, transform
from realtime.semantic_memory.depth import PointWindow, ViewConfig, patch_depth, render_view
from realtime.semantic_memory.objects import locate
from realtime.semantic_memory.resolve import ResolveConfig, Target, resolve
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import DetectorConfig, SimDetector, word_vector
from realtime.simulation.sensors import Mid360, PoseHistory, SimCamera
from realtime.simulation.world import SCENES

N, seed = int(sys.argv[1]), int(sys.argv[2])
rng = np.random.default_rng(seed)
world = SCENES["office"]()
scene, _ = world.scene()
cam = SimCamera(named_camera("forward", (320, 240)), np.random.default_rng(3), noise=0.0)
H, TRUE, last = g1.STANDING_PELVIS_HEIGHT, np.array([12.4, 2.9, 0.525]), len(world.items) - 1
V = word_vector("extinguisher")
# ideal map
cell, origin = 0.05, np.array([-2.0, -4.0])
gx, gy = np.meshgrid(origin[0] + (np.arange(304) + 0.5) * cell, origin[1] + (np.arange(160) + 0.5) * cell)
state = np.ones(gx.shape, np.uint8)
for i in world.items:
    if i.label in ("floor",) or i.center[2] - (i.size[2] if i.shape == "box" else i.size[1]) / 2 > 1.4:
        continue
    if i.shape == "box":
        state[(np.abs(gx - i.center[0]) <= i.size[0] / 2) & (np.abs(gy - i.center[1]) <= i.size[1] / 2)] = 2
    else:
        state[np.hypot(gx - i.center[0], gy - i.center[1]) <= i.size[0]] = 2
esdf = np.maximum(0, (_core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * cell).astype(np.float32)


def look(x, y, yaw, pictures, k):
    """Positions of the extinguisher in several pictures from one place."""
    T = make(rot("z", yaw), [x, y, H]) @ g1.T_BODY_IMU
    out = []
    lidar, window, t = Mid360(np.random.default_rng(1000 * seed + k)), PointWindow(2.7), 10.0
    for j in range(24 + 5 * (pictures - 1)):
        h = PoseHistory(0.6)
        for tt in np.arange(t - 2.2 + 0.1 * j, t - 2.2 + 0.1 * j + 0.12, 0.02):
            h.add(tt, T[:3, :3], T[:3, 3])
        s = lidar.scan(scene, h, t - 2.0 + 0.1 * j)
        window.add(t - 2.0 + 0.1 * j, transform(T @ g1.T_IMU_LIDAR, s.points if hasattr(s, "points") else s.xyz).astype(np.float32))
        if j >= 23 and (j - 23) % 5 == 0:
            tp = t - 2.0 + 0.1 * j - 0.4
            history = PoseHistory()
            for tt in np.arange(tp - 0.1, tp + 0.1, 0.0025):
                history.add(tt, T[:3, :3], T[:3, 3])
            image, _ = cam.capture(scene, history, tp)
            sim = SimpleNamespace(history=history, camera=cam, scene=scene, world=world, walker_ids=[], robot=SimpleNamespace(t=tp), fault=lambda k: None)
            det = SimDetector(DetectorConfig(miss=0.0, spread=0.0), 0, ViewConfig(patch=16)).attach(sim)
            view = render_view(image, cam.model, T @ cam.model.T_imu_cam, ViewConfig(patch=16), tp)
            det.submit(view.image, tp, [])
            f = det._ready[1]
            pd = patch_depth(window.around(tp, 2.0, 0.4), view)
            best = [locate(pd, b, 16) for b, s in zip(f.boxes, f.scores(V)[:, 0]) if s > 0.25]
            out.append(best[0] if best else None)
    return out


start, wrong, confirmed, seen_boxes = time.monotonic(), [], 0, 0
n = 0
while n < N and time.monotonic() - start < 235:
    x, y = rng.uniform(5.0, 9.8), rng.uniform(-0.6, 0.5)
    if world.clearance(np.array([x, y])) <= 0.45:
        continue
    eye = np.array([x, y, 1.27])
    q = np.array([[12.4 + a, 2.9 + b, z] for z in np.arange(0.27, 0.8, 0.04) for a, b in ((0, 0), (0.06, -0.04), (-0.05, 0.05))]) - eye
    _, prim, _ = scene.cast(eye.astype(np.float32)[None], (q / np.linalg.norm(q, axis=1, keepdims=True)).astype(np.float32), 20.0)
    if (prim == last).sum() < 3:
        continue
    n += 1
    p = look(x, y, np.arctan2(2.9 - y, 12.4 - x) + rng.uniform(-0.5, 0.5), 1, n)[0]
    if p is None:
        continue
    seen_boxes += 1
    if np.linalg.norm(p.center - TRUE) < 1.0:
        continue
    r = 0.5 * min(p.size, 2.0)
    pts = p.center + r * np.array([[1.0, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]])
    below = max(0.0, 1.2 - p.center[2])
    need = below / np.tan(np.clip(0.88 - 0.09, 0.2, 1.4)) - r
    z = resolve(0, [Target(pts, 0.1, 0.6, "", max(0.9, min(need, 2.0)))], np.array([x, y]), state, esdf, origin, cell, ResolveConfig(), lambda a, b: False)
    if not z.ok:
        wrong.append((p.center.round(2).tolist(), z.status.value))
        continue
    reach = 0.5 + 0.5 * min(p.size, 2.0)
    views = look(*z.position, z.yaw, 4, 5000 + n)
    at = [None if v is None else round(float(np.linalg.norm(v.center - p.center)), 2) for v in views]
    yes = sum(a is not None and a < reach for a in at)
    confirmed += yes >= 2
    wrong.append((p.center.round(2).tolist(), f"{np.linalg.norm(p.center - TRUE):.1f} m from the thing; stands at {z.position.round(2).tolist()}, distance of the boxes to the wrong place {at}, yes {yes} -> {'FOUND at the wrong place' if yes >= 2 else 'gone'}"))
print(f"{n} poses, {seen_boxes} boxes, {len(wrong)} of them more than 1 m wrong; confirmed at the wrong place {confirmed}")
for w in wrong:
    print("  ", *w)
