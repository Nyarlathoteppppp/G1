"""How well are the boxes of the simulated detector (which are perfect) located by `locate`? Standing robot, true poses, office scene."""
import sys
from collections import defaultdict
from types import SimpleNamespace

import numpy as np

from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.semantic_memory.depth import PointWindow, ViewConfig, patch_depth, render_view
from realtime.semantic_memory.objects import locate
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import DetectorConfig, SimDetector, word_vector
from realtime.simulation.sensors import Mid360, PoseHistory, SimCamera
from realtime.simulation.world import SCENES

N, seed = int(sys.argv[1]), int(sys.argv[2])
FOCUS = len(sys.argv) > 3
rng = np.random.default_rng(seed)
world = SCENES["office"]()
scene, _ = world.scene()
cam = SimCamera(named_camera("forward", (320, 240)), np.random.default_rng(3), noise=0.0)
names = sorted({i.label for i in world.items} - {"wall", "floor", "ceiling", "pit", ""})
V = np.array([word_vector(n) for n in names])
H = g1.STANDING_PELVIS_HEIGHT


def outside(p, item):
    """Distance from a point to the surface of an item, 0 inside."""
    q = np.abs(p - np.array(item.center))
    if item.shape == "box":
        return float(np.linalg.norm(np.maximum(q - np.array(item.size) / 2, 0)))
    d = p - np.array(item.center)
    return float(np.hypot(max(0, np.hypot(d[0], d[1]) - item.size[0]), max(0, abs(d[2]) - item.size[1] / 2)))


rows = []
import time
start = time.monotonic()
for n in range(N):
    if time.monotonic() - start > 230:
        N = n
        break
    while True:
        x, y = (rng.uniform(-1.2, 12.6), rng.uniform(-3.2, 3.2)) if not FOCUS else (rng.uniform(5.0, 9.8), rng.uniform(-0.6, 0.5))
        if world.clearance(np.array([x, y])) > 0.45:
            if not FOCUS:
                break
            eye = np.array([x, y, 1.27])
            q = np.array([[12.4 + a, 2.9 + b, z] for z in np.arange(0.27, 0.8, 0.04) for a, b in ((0, 0), (0.06, -0.04), (-0.05, 0.05))]) - eye
            _, prim, _ = scene.cast(eye.astype(np.float32)[None], (q / np.linalg.norm(q, axis=1, keepdims=True)).astype(np.float32), 20.0)
            if (prim == len(world.items) - 1).sum() >= 3:
                break
    yaw = rng.uniform(-np.pi, np.pi) if not FOCUS else np.arctan2(2.9 - y, 12.4 - x) + rng.uniform(-0.5, 0.5)
    T = make(rot("z", yaw), [x, y, H]) @ g1.T_BODY_IMU
    history = PoseHistory()
    t = 10.0
    lidar, window = Mid360(np.random.default_rng(seed * 1000 + n)), PointWindow(2.7)
    for k in range(24):
        h = PoseHistory(0.6)
        for tt in np.arange(t - 2.2 + 0.1 * k, t - 2.2 + 0.1 * k + 0.12, 0.02):
            h.add(tt, T[:3, :3], T[:3, 3])
        s = lidar.scan(scene, h, t - 2.0 + 0.1 * k)
        window.add(s.t_end if hasattr(s, "t_end") else t - 2.0 + 0.1 * k, transform(T @ g1.T_IMU_LIDAR, s.points if hasattr(s, "points") else s.xyz).astype(np.float32))
    for tt in np.arange(t - 0.1, t + 0.1, 0.0025):
        history.add(tt, T[:3, :3], T[:3, 3])
    image, _ = cam.capture(scene, history, t)
    sim = SimpleNamespace(history=history, camera=cam, scene=scene, world=world, walker_ids=[], robot=SimpleNamespace(t=t), fault=lambda k: None)
    det = SimDetector(DetectorConfig(miss=0.0, spread=0.0), 0, ViewConfig(patch=16)).attach(sim)
    T_cam = T @ cam.model.T_imu_cam
    view = render_view(image, cam.model, T_cam, ViewConfig(patch=16), t)
    det.submit(view.image, t, [])
    _, found, _ = det._ready
    d = patch_depth(window.around(t, 2.0, 0.4), view)
    for b, v in zip(found.boxes, found.vectors):
        name = names[int((V @ v).argmax())]
        p = locate(d, b, 16)
        if p is None:
            rows.append((name, np.nan, np.nan, np.nan, b, (x, y, yaw)))
            continue
        items = [i for i in world.items if i.label == name]
        e = min(outside(p.center, i) for i in items)
        c = T_cam[:3, 3]
        true = min(np.linalg.norm(np.array(i.center) - c) for i in items)
        rows.append((name, e, float(np.linalg.norm(p.center - c)), true, b, (x, y, yaw)))

by = defaultdict(list)
for r in rows:
    by[r[0]].append(r)
print(f"{N} poses, {len(rows)} boxes")
for name in names + ["all"]:
    g = rows if name == "all" else by[name]
    e = np.array([r[1] for r in g])
    ok = np.isfinite(e)
    far = np.array([(r[2] < r[3] - 0.6) for r in g])[ok]
    if ok.any():
        print(f"{name:14s} {len(g):4d} boxes, {np.mean(~ok):5.1%} without a place, error > 0.3 m {np.mean(e[ok] > 0.3):5.1%}, > 0.6 m {np.mean(e[ok] > 0.6):5.1%}, > 1 m {np.mean(e[ok] > 1):5.1%}, of these in front of the thing {np.mean(far[e[ok] > 0.6]) if (e[ok] > 0.6).any() else 0:4.0%}, largest {np.nanmax(e):.2f} m")
print("examples of the extinguisher:")
for r in [r for r in by["extinguisher"] if r[1] > 0.6][:12]:
    print(f"   robot ({r[5][0]:.2f}, {r[5][1]:.2f}, {r[5][2]:.2f}) box {r[4].round(0).tolist()} located at {r[2]:.2f} m, really {r[3]:.2f} m away")
