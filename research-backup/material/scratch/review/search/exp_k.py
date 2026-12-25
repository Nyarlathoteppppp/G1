"""What the check from close by can see of a thing on a wall, by its height. Robot stands where `ObjectSearch._resolve` puts it: 0.9 + r + 0.1 m from the centre, facing it."""
from types import SimpleNamespace

import numpy as np

from realtime.config import g1
from realtime.geometry import make, rot, transform
from realtime.semantic_memory.depth import PointWindow, ViewConfig, patch_depth, render_view
from realtime.semantic_memory.objects import locate
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import DetectorConfig, SimDetector
from realtime.simulation.sensors import Mid360, PoseHistory, SimCamera
from realtime.simulation.world import World

SIZE = 0.25
for name in ("forward", "factory"):
    print(f"camera {name}: height of the centre above the floor -> box in the picture, distance from LiDAR (None = no place)")
    for z in (0.3, 0.6, 0.8, 1.0, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.9):
        w = World(name="wall")
        w.floor(-3, -3, 3, 3).wall(3.0, -3, 3.0, 3).wall(-3, -3, -3, 3).wall(-3, 3, 3, 3).wall(-3, -3, 3, -3)
        w.box(2.90, -SIZE / 2, z - SIZE / 2, 2.94, SIZE / 2, z + SIZE / 2, color_a=(0.9, 0.1, 0.1), color_b=(0.8, 0.1, 0.1), label="sign")
        scene, _ = w.scene()
        below = max(0.0, 1.2 - z)
        floor_angle = {"forward": 0.88, "factory": 1.2}[name]
        r = 0.5 * SIZE
        d = max(0.9, min(below / np.tan(np.clip(floor_angle - 0.09, 0.2, 1.4)) - r, 2.0)) + r + 0.1
        T = make(np.eye(3), [2.9 - d, 0.0, g1.STANDING_PELVIS_HEIGHT]) @ g1.T_BODY_IMU
        t, lidar, window = 10.0, Mid360(np.random.default_rng(1)), PointWindow(2.7)
        for k in range(24):
            h = PoseHistory(0.6)
            for tt in np.arange(t - 2.2 + 0.1 * k, t - 2.2 + 0.1 * k + 0.12, 0.02):
                h.add(tt, T[:3, :3], T[:3, 3])
            s = lidar.scan(scene, h, t - 2.0 + 0.1 * k)
            window.add(t - 2.0 + 0.1 * k, transform(T @ g1.T_IMU_LIDAR, s.points if hasattr(s, "points") else s.xyz).astype(np.float32))
        history = PoseHistory()
        for tt in np.arange(t - 0.1, t + 0.1, 0.0025):
            history.add(tt, T[:3, :3], T[:3, 3])
        cam = SimCamera(named_camera(name, (320, 240)), np.random.default_rng(3), noise=0.0)
        image, _ = cam.capture(scene, history, t)
        sim = SimpleNamespace(history=history, camera=cam, scene=scene, world=w, walker_ids=[], robot=SimpleNamespace(t=t), fault=lambda k: None)
        det = SimDetector(DetectorConfig(miss=0.0, spread=0.0), 0, ViewConfig(patch=16)).attach(sim)
        view = render_view(image, cam.model, T @ cam.model.T_imu_cam, ViewConfig(patch=16), t)
        det.submit(view.image, t, [])
        _, found, _ = det._ready
        pd = patch_depth(window.around(t, 2.0, 0.4), view)
        p = [locate(pd, b, 16) for b in found.boxes]
        far = [None if q is None else (round(q.distance, 2), "error %.2f m" % np.linalg.norm(q.center - [2.9, 0, z])) for q in p]
        print(f"   z {z:.1f} m, robot {d:.2f} m away: {[b.round(0).tolist() for b in found.boxes] or 'NOT IN THE PICTURE'} {far if len(found) else ''}")
