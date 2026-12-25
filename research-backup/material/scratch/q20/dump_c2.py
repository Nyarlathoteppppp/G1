"""Points inside the boxes of a perfect detector, for comparing ways to locate a box. `focus`: the extinguisher seen through the door."""
import pickle, sys, time
from types import SimpleNamespace
import numpy as np
from realtime.config import g1
from realtime.geometry import make, rot, transform
from realtime.semantic_memory.depth import PointWindow, ViewConfig, patch_depth, render_view
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import DetectorConfig, SimDetector, word_vector
from realtime.simulation.sensors import Mid360, PoseHistory, SimCamera
from realtime.simulation.world import SCENES

N, seed, FOCUS, out = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3] == "focus", sys.argv[4]
rng = np.random.default_rng(seed)
world = SCENES["office"]()
scene, _ = world.scene()
cam = SimCamera(named_camera("forward", (320, 240)), np.random.default_rng(3), noise=0.0)
names = sorted({i.label for i in world.items} - {"wall", "floor", "ceiling", "pit", ""})
V = np.array([word_vector(n) for n in names])
H, rows, t0 = g1.STANDING_PELVIS_HEIGHT, [], time.monotonic()
for n in range(N):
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
    T, t = make(rot("z", yaw), [x, y, H]) @ g1.T_BODY_IMU, 10.0
    history, lidar, window = PoseHistory(), Mid360(np.random.default_rng(seed * 1000 + n)), PointWindow(2.7)
    for k in range(24):
        h = PoseHistory(0.6)
        for tt in np.arange(t - 2.2 + 0.1 * k, t - 2.2 + 0.1 * k + 0.12, 0.02):
            h.add(tt, T[:3, :3], T[:3, 3])
        s = lidar.scan(scene, h, t - 2.0 + 0.1 * k)
        window.add(s.t_end, transform(T @ g1.T_IMU_LIDAR, s.xyz).astype(np.float32))
    for tt in np.arange(t - 0.1, t + 0.1, 0.0025):
        history.add(tt, T[:3, :3], T[:3, 3])
    image, _ = cam.capture(scene, history, t)
    sim = SimpleNamespace(history=history, camera=cam, scene=scene, world=world, walker_ids=[], robot=SimpleNamespace(t=t), fault=lambda k: None)
    det = SimDetector(DetectorConfig(miss=0.0, spread=0.0), 0, ViewConfig(patch=16)).attach(sim)
    view = render_view(image, cam.model, T @ cam.model.T_imu_cam, ViewConfig(patch=16), t)
    det.submit(view.image, t, [])
    found = det._ready[1]
    d = patch_depth(window.around(t, 2.0, 0.4), view)
    rows.append(dict(pose=(x, y, yaw), eye=(T @ cam.model.T_imu_cam)[:3, 3], K=view.K, boxes=found.boxes.copy(), names=[names[int((V @ v).argmax())] for v in found.vectors],
                     pixels=d.pixels, seen=d.seen, depth=d.depth, points=d.points, valid=d.valid))
    if n % 10 == 9:
        pickle.dump(rows, open(out + ".tmp", "wb")); import os; os.replace(out + ".tmp", out)
        print(n + 1, "poses", round(time.monotonic() - t0), "s", flush=True)
