"""Finding 7: what is inside the box of a thing that is seen through a door? Simulated office, standing robot, true pose, perfect boxes. Also tries two alternatives for `locate`."""
import sys
import time
from types import SimpleNamespace

import numpy as np

from realtime.config import g1
from realtime.geometry import make, rot, transform
from realtime.semantic_memory.depth import PointWindow, ViewConfig, patch_depth, render_view
from realtime.semantic_memory.objects import ObjectConfig, locate
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import DetectorConfig, SimDetector, word_vector
from realtime.simulation.sensors import Mid360, PoseHistory, SimCamera
from realtime.simulation.world import SCENES

N, seed = int(sys.argv[1]), int(sys.argv[2])
rng = np.random.default_rng(seed)
world = SCENES["office"]()
scene, _ = world.scene()
cam = SimCamera(named_camera("forward", (320, 240)), np.random.default_rng(3), noise=0.0)
TRUE, V, last = np.array([12.4, 2.9, 0.525]), word_vector("extinguisher"), len(world.items) - 1


def look(x, y, yaw, k):
    T, t = make(rot("z", yaw), [x, y, g1.STANDING_PELVIS_HEIGHT]) @ g1.T_BODY_IMU, 10.0
    lidar, window = Mid360(np.random.default_rng(100 * seed + k)), PointWindow(2.7)
    for j in range(24):
        h = PoseHistory(0.6)
        for tt in np.arange(t - 2.2 + 0.1 * j, t - 2.2 + 0.1 * j + 0.12, 0.02):
            h.add(tt, T[:3, :3], T[:3, 3])
        s = lidar.scan(scene, h, t - 2.0 + 0.1 * j)
        window.add(t - 2.0 + 0.1 * j, transform(T @ g1.T_IMU_LIDAR, s.xyz).astype(np.float32))
    history = PoseHistory()
    for tt in np.arange(t - 0.1, t + 0.1, 0.0025):
        history.add(tt, T[:3, :3], T[:3, 3])
    image, _ = cam.capture(scene, history, t)
    sim = SimpleNamespace(history=history, camera=cam, scene=scene, world=world, walker_ids=[], robot=SimpleNamespace(t=t), fault=lambda k: None)
    det = SimDetector(DetectorConfig(miss=0.0, spread=0.0), 0, ViewConfig(patch=16)).attach(sim)
    view = render_view(image, cam.model, T @ cam.model.T_imu_cam, ViewConfig(patch=16), t)
    det.submit(view.image, t, [])
    f = det._ready[1]
    return f, patch_depth(window.around(t, 2.0, 0.4), view), T, (window.around(t, 2.0, 0.4), view)


def patches_in(d, box, patch=16):
    x0, y0, x1, y1 = box
    mx, my = 0.1 * (x1 - x0), 0.1 * (y1 - y0)
    rows, cols = d.depth.shape
    u, v = (np.arange(cols) + 0.5) * patch, (np.arange(rows) + 0.5) * patch
    inside = ((v >= y0 + my) & (v <= y1 - my))[:, None] & ((u >= x0 + mx) & (u <= x1 - mx))[None, :]
    if not inside.any():
        inside[int(np.clip((y0 + y1) / 2 / patch, 0, rows - 1)), int(np.clip((x0 + x1) / 2 / patch, 0, cols - 1))] = True
    return inside & d.valid


def by_points(raw, box, shrink=0.1, least=3, share=0.25, gap=0.5):
    """`locate` with the points inside the box instead of the patches that touch it."""
    from realtime.geometry import inv
    pts, view = raw
    q = transform(inv(view.T_ref_view), np.asarray(pts, float))
    z = q[:, 2]
    ok = z > 0.3
    u, v = view.K[0, 0] * q[:, 0] / np.maximum(z, 1e-3) + view.K[0, 2], view.K[1, 1] * q[:, 1] / np.maximum(z, 1e-3) + view.K[1, 2]
    x0, y0, x1, y1 = box
    mx, my = shrink * (x1 - x0), shrink * (y1 - y0)
    ok &= (u >= x0 + mx) & (u <= x1 - mx) & (v >= y0 + my) & (v <= y1 - my)
    if ok.sum() < least:
        return None
    z, p = z[ok], np.asarray(pts, float)[ok]
    o = np.argsort(z)
    z, p = z[o], p[o]
    groups = np.split(np.arange(len(z)), np.flatnonzero(np.diff(z) > np.maximum(gap, 0.1 * z[:-1])) + 1)
    g = next((g for g in groups if len(g) >= share * len(z)), max(groups, key=len))
    return np.median(p[g], axis=0)


start, n, rows, alt = time.time(), 0, [], []
while n < N and time.time() - start < 200:
    x, y = rng.uniform(5.0, 9.8), rng.uniform(-0.6, 0.5)
    if world.clearance(np.array([x, y])) <= 0.45:
        continue
    eye = np.array([x, y, 1.27])
    q = np.array([[12.4 + a, 2.9 + b, z] for z in np.arange(0.27, 0.8, 0.04) for a, b in ((0, 0), (0.06, -0.04), (-0.05, 0.05))]) - eye
    _, prim, _ = scene.cast(eye.astype(np.float32)[None], (q / np.linalg.norm(q, axis=1, keepdims=True)).astype(np.float32), 20.0)
    if (prim == last).sum() < 3:
        continue
    n += 1
    f, d, T, raw = look(x, y, np.arctan2(2.9 - y, 12.4 - x) + rng.uniform(-0.4, 0.4), n)
    for b, s in zip(f.boxes, f.scores(V)[:, 0]):
        if s < 0.25:
            continue
        use = patches_in(d, b)
        p = locate(d, b, 16)
        r2 = by_points(raw, b)
        alt.append(None if r2 is None else float(np.linalg.norm(r2 - TRUE)))
        real = float(np.linalg.norm(TRUE - T[:3, 3]))
        rows.append((None if p is None else float(np.linalg.norm(p.center - TRUE)), int(use.sum()), np.sort(d.depth[use]).round(1).tolist(), d.spread[use].round(1).tolist(), real, (b[2] - b[0], b[3] - b[1]), (round(x, 2), round(y, 2)), None if p is None else p.center.round(2).tolist(),
                     [None if (r := locate(d, b, 16, ObjectConfig(front_share=c))) is None else float(np.linalg.norm(r.center - TRUE)) for c in (0.5, 0.6)]))
ok = [r for r in rows if r[0] is not None]
wrong = [r for r in ok if r[0] > 1.0]
print(f"{n} places in the corridor from which the extinguisher is visible, {len(rows)} boxes, {len(ok)} located, {len(wrong)} more than 1 m wrong")
for r in wrong[:12]:
    print(f"   robot {r[6]}, thing {r[4]:.1f} m away, box {r[5][0]:.0f} x {r[5][1]:.0f} px, {r[1]} patches with depths {r[2]}, spread {r[3]} -> placed at {r[7]}, {r[0]:.1f} m off")
print("patches in the box: wrong", np.bincount([r[1] for r in wrong], minlength=1).tolist(), "right", np.bincount([r[1] for r in ok if r[0] <= 1.0], minlength=1).tolist())
for k, c in enumerate((0.5, 0.6)):
    print(f"front_share {c}: {sum(r[8][k] is not None and r[8][k] > 1 for r in rows)} wrong")
print("largest spread of the used patches: wrong ones", sorted(round(max(r[3]), 1) for r in wrong), "| right ones", np.percentile([max(r[3]) for r in ok if r[0] <= 1], [50, 90, 100]).round(2).tolist())

a = [q for q in alt if q is not None]
print(f"with the points inside the box instead of the patches: {len(a)} of {len(alt)} located, {sum(q > 1 for q in a)} more than 1 m wrong")
