"""Frames of a recorded closed loop: the map as built so far, with the robot walking in it.   simframes.py REC.npy OUTDIR PERIOD INDICES|all[:k/n]"""
import os, sys, time
os.environ["MUJOCO_GL"] = "egl"
from pathlib import Path
import cv2, mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).parent))
from lib import *
from realtime.config import g1
from realtime.simulation.robot import G1Robot
from realtime.simulation.world import SCENES
rec = np.load(sys.argv[1], allow_pickle=True)[0]; out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True); period = float(sys.argv[3]); part = sys.argv[4]
S, maps, scene = rec["states"], rec["maps"], rec["report"]["scene"]
W, H, SS = 1200, 600, 2
shape = (H * SS, W * SS)                              # of the robot and the lines; the map is drawn at half of it
world = SCENES[scene]()
robot = G1Robot(world); m, d = robot.model, robot.data
m.vis.global_.offwidth, m.vis.global_.offheight = shape[1], shape[0]
VIEW = {"office": ((5.7, -11.2, 12.6), (5.7, -0.55, -0.3), 47), "crossing": ((-6.5, -9.5, 8.5), (5.0, -0.2, 0.0), 50)}[scene]
eye, at, fov = map(np.asarray, VIEW)
f, pr = pinhole(shape, float(fov)); T = look_at(eye, at); Ti = np.linalg.inv(T)
m.vis.global_.fovy = float(np.degrees(2 * np.arctan(shape[0] / 2 / f)))
for i in range(m.ngeom):                                    # only the robot and the pedestrians are drawn, the rest is the map
    n = m.geom(i).name
    if n.startswith("item_") or n == "floor" or m.geom_bodyid[i] == 0:
        m.geom_rgba[i] = 0
    elif n.startswith("walker"):
        m.geom_rgba[i] = [0.95, 0.45, 0.19, 1]
m.vis.headlight.ambient[:] = 0.45; m.vis.headlight.diffuse[:] = 0.55; m.vis.headlight.specular[:] = 0.2
cam = mujoco.MjvCamera(); v = at - eye; cam.lookat[:] = at; cam.distance = np.linalg.norm(v)
cam.azimuth = np.degrees(np.arctan2(v[1], v[0])); cam.elevation = np.degrees(np.arcsin(v[2] / np.linalg.norm(v)))
R = mujoco.Renderer(m, shape[0], shape[1]); opt = mujoco.MjvOption(); opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
t = np.array([s["t"] for s in S]); tm = np.array([x[0] for x in maps])
times = np.arange(1.0, t[-1], period); times = np.r_[times, t[-1]]
if part.startswith("all"):
    k, n = map(int, part[4:].split("/")) if ":" in part else (0, 1)
    want = range(len(times) * k // n, len(times) * (k + 1) // n)
else:
    want = [int(i) % len(times) for i in part.split(",")]
way = np.array([s["q"][:3] for s in S])
f1, pr1 = pinhole((H, W), float(fov))
walls = [i for i in world.items if i.label == "wall"]
def low(p):                                                 # for the picture only: walls are cut at knee height, so that one can look into the rooms
    keep = p[:, 2] < 1.6
    for w in walls:
        q = (np.abs(p[:, :2] - np.asarray(w.center[:2])) < np.asarray(w.size[:2]) / 2 + 0.09).all(1)
        keep &= ~q | (p[:, 2] < 0.42)
    return keep
def draw(im, P, color, wide, halo=True):
    c = P @ Ti[:3, :3].T + Ti[:3, 3]; uv = [np.round(pr(c) * 16).astype(np.int32)]
    if halo:
        cv2.polylines(im, uv, False, (5, 19, 30), wide + 4, cv2.LINE_AA, 4)
    cv2.polylines(im, uv, False, color, wide, cv2.LINE_AA, 4)
for i in want:
    s = S[int(np.argmin(np.abs(t - times[i])))]; k = int(np.searchsorted(tm, s["t"], "right")) - 1
    xyz, rgb, views = maps[max(k, 0)][1:]
    Tw = s["T"] if s["T"] is not None else S[-1]["T"]
    p = xyz @ Tw[:3, :3].T + Tw[:3, 3]; q = low(p) & (p[:, 2] > -0.8); p, c, vw = p[q], rgb[q].astype(np.float32), views[q]
    bare = vw < 1; h = np.clip(p[bare, 2] / 1.1, 0, 1)[:, None]; c[bare] = np.array([24, 52, 70]) * (1 - h) + np.array([70, 112, 132]) * h
    im, z = render(p, c, T, pr1, f1, (H, W), 0.05, fat=1.12, far=60, weight=np.where(bare, 0.02, 1.0), largest=7)
    im = cv2.resize(np.clip(im + 0.5, 0, 255).astype(np.uint8), (shape[1], shape[0]), interpolation=cv2.INTER_CUBIC); z = cv2.resize(z, (shape[1], shape[0]), interpolation=cv2.INTER_NEAREST)
    if s["path"] is not None and s["mode"] not in ("arrived", "idle"):
        P = np.c_[s["path"], np.zeros(len(s["path"]))] @ Tw[:3, :3].T + Tw[:3, 3]; P[:, 2] = 0.05
        draw(im, P, (255, 255, 255), 4)
    j = int(np.searchsorted(t, s["t"])); P = way[:j + 1:4].copy(); P[:, 2] = 0.05
    if len(P) > 1:
        draw(im, P, (94, 234, 212), 5)
    d.qpos[:] = s["q"]
    for w, b in enumerate(robot._mocap):
        d.mocap_pos[b] = [*rec["walkers"][int(np.argmin(np.abs(t - s["t"])))][w], world.walkers[w].height / 2]
    mujoco.mj_forward(m, d)
    R.update_scene(d, cam, opt); a = R.render().copy(); R.enable_depth_rendering(); dz = R.render().copy(); R.disable_depth_rendering()
    u = np.arange(shape[1]) + 0.5 - shape[1] / 2; vv = np.arange(shape[0]) + 0.5 - shape[0] / 2
    dist = dz * np.sqrt(1 + (u[None] ** 2 + vv[:, None] ** 2) / f ** 2)
    mask = (dz < 50) & (dist < z + 0.12)
    im[mask] = a[mask]
    if s["target"] is not None:
        P = Tw[:3, :3] @ s["target"] + Tw[:3, 3]; x, y = np.round(pr((P @ Ti[:3, :3].T + Ti[:3, 3])[None])[0]).astype(int)
        cv2.circle(im, (x, y), 38, (5, 19, 30), 12, cv2.LINE_AA); cv2.circle(im, (x, y), 38, (244, 114, 48), 6, cv2.LINE_AA)
    im = cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA)
    np.savez(out / f"{i:03d}.npz", im=im, t=s["t"], way=s["walked"], mode=s["mode"], search=str(s["search"]), looked=-1.0 if s["looked"] is None else s["looked"], total=len(xyz))
    print(i, round(s["t"], 1), s["mode"], s["search"], len(xyz), flush=True)
