"""Lock-step simulation (real FrontEnd + CameraMonitor, unchanged code), the camera calibration is EXACT. The picture is not always a clean view of the
room: part of it shows the robot itself (hands or a carried box in front of the camera, fixed or swinging with the step), the lens is covered or it is dark.
usage: arm.py SEED [--scene office] [--seconds 110]"""
import argparse, json, time
import cv2
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig
from realtime.runtime.messages import PoseHistory
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES

ap = argparse.ArgumentParser()
ap.add_argument("seed", type=int); ap.add_argument("--scene", default="office"); ap.add_argument("--seconds", type=float, default=110.0)
ap.add_argument("--camera", default="forward"); ap.add_argument("--tour", action="append", default=[]); ap.add_argument("--rest", type=float, default=4.0)
ap.add_argument("--only", nargs="*", default=[])
a = ap.parse_args()
tour = [tuple(map(float, t.split(","))) for t in a.tour] or [(11.3, 2.4), (10.8, -2.4), (5.5, -2.1), (0.0, 0.0)]
world = SCENES[a.scene](); world.goal = (*tour[0], None)
sim = ClosedLoop(world, RunConfig(a.seed, a.seconds, camera=a.camera, camera_size=(320, 240), tour=tuple(tour[1:]), rest=a.rest))
model, true = sim.camera.model, CameraCalibration.of(sim.camera.model)
W, H = model.width, model.height
rng = np.random.default_rng(0)
texture = cv2.GaussianBlur(rng.uniform(0, 255, (H * 2, W * 2, 3)).astype(np.float32), (0, 0), 4)
texture = np.clip((texture - texture.mean()) * 6 + 90, 0, 255).astype(np.uint8)          # clothes, cables, joints of the arms
noise = np.random.default_rng(1)

hull = np.clip((texture.astype(np.float32) - 90) * 0.10 + 48, 0, 255).astype(np.uint8)       # the robot's own dark covers, little texture
card = np.clip((texture.astype(np.float32) - 90) * 0.15 + np.array([90, 130, 165]), 0, 255).astype(np.uint8)       # cardboard
def box(im):
    """A box that the robot carries: the lower quarter of the picture, edges and all."""
    out = im.copy(); out[int(0.72 * H):, int(0.06 * W):int(0.94 * W)] = card[int(0.72 * H):H, int(0.06 * W):int(0.94 * W)]
    return out
def arms(im, share, swing=0.0, t=0.0, texture=texture):
    """Two fore-arms that reach into the picture from below, `share` of the area, moving by `swing` pixels with the step (1 Hz)."""
    mask = np.zeros((H, W), np.uint8)
    w = share * W * H / (2 * 0.55 * H)
    for s, phase in ((0.22, 0.0), (0.78, np.pi)):
        d = swing * np.array([0.3, 1.0]) * np.sin(2 * np.pi * t + phase)
        x, y = s * W + d[0], 0.45 * H + d[1]
        cv2.fillPoly(mask, [np.array([[x - w / 2, H + 40], [x + w / 2, H + 40], [x + w / 2.6, y], [x - w / 2.6, y]], np.int32)], 1)
    out = im.copy(); out[mask > 0] = texture[:H, :W][mask > 0]
    return out
def hands(im, share, swing=0.0, t=0.0):
    """Hands and fore-arms of a walking robot in the two lower corners, as a head camera that looks down sees them."""
    mask, h = np.zeros((H, W), np.uint8), 0.42 * H
    w = share * W * H / (2 * 0.75 * h)
    for side, phase in ((0, 0.0), (1, np.pi)):
        d = swing * np.sin(2 * np.pi * t + phase)
        x = np.array([-5, w, 0.7 * w, 0.25 * w, -5]); y = np.array([H + 60, H + 60, H - 0.8 * h + d, H - h + d, H - 0.7 * h + d])
        cv2.fillPoly(mask, [np.column_stack([W - x if side else x, y]).astype(np.int32)], 1)
    out = im.copy(); out[mask > 0] = hull[:H, :W][mask > 0]
    return out
def black(im, t): return np.clip(noise.normal(2, 1.5, im.shape), 0, 255).astype(np.uint8)
def covered(im, t): return np.clip(noise.normal(60, 3, im.shape) + np.linspace(-15, 15, W)[None, :, None], 0, 255).astype(np.uint8)
def dark(im, t): return np.clip(im * 0.04 + noise.normal(1, 1.5, im.shape), 0, 255).astype(np.uint8)
def later(f, t0): return lambda im, t: f(im, t) if t > t0 else im
VIEWS = {"clean": lambda im, t: im, "arms 15 %": lambda im, t: arms(im, 0.15), "arms 30 %": lambda im, t: arms(im, 0.30), "arms 25 % swinging": lambda im, t: arms(im, 0.25, 12.0, t),
         "grey arms 15 %": lambda im, t: arms(im, 0.15, 0.0, t, hull), "grey arms 15 % swinging": lambda im, t: arms(im, 0.15, 12.0, t, hull), "carried box 25 %": lambda im, t: box(im),
         "hands 8 %": lambda im, t: hands(im, 0.08), "hands 8 % swinging": lambda im, t: hands(im, 0.08, 15.0, t), "hands 4 % swinging": lambda im, t: hands(im, 0.04, 15.0, t),
         "covered from 40 s": later(covered, 40.0), "dark from the start": dark, "dark from 40 s": later(dark, 40.0), "black from the start": black}
class Case:
    def __init__(self, name, error=(0, 0, 0)):
        self.name, self.view, self.rows, self.poses = name, VIEWS[name], [], PoseHistory(30.0)
        self.belief = true.plus(-injection(*error)).apply(model)
        self.m = CameraMonitor(self.poses, MonitorConfig(adopt=True), say=lambda s: print(f"[{name}] {sim.robot.t:.1f}: {s}", flush=True))
    def packet(self, p):
        self.poses.add(p.trajectory); self.m.on_scan(p)
        if self.m.step():
            c = self.m._cameras.get(0)
            if c is not None and c.status is not None:
                e = c.status.calibration.minus(true) * DISPLAY_UNITS
                self.rows.append((c.t, np.linalg.norm(e[:3]), np.linalg.norm(e[3:6]), e[6], c.found, bool(c.tracker and c.tracker.settled)))
cases = [Case(n) for n in VIEWS if not a.only or n in a.only]
core = sim.core.map; on_packet = core.on_packet
def packet(p):
    for c in cases: c.packet(p)
    return on_packet(p)
first = {}
def image(k, cam, im, t):
    for c in cases:
        seen = c.view(im, t)
        if t > 20 and c.name not in first:
            first[c.name] = seen
        c.m.offer_image(0, c.belief, seen, t)
core.on_packet, core.offer_image = packet, image
w = time.time(); r = sim.run()
cv2.imwrite("/tmp/claude-0/s/952302915169/scratchpad/review2/cam/arm_views_%s_%d.png" % (a.camera, len(cases)), np.hstack([first[c.name] for c in cases if c.name in first]))
print(f"scene {a.scene}, seed {a.seed}: {r['time_s']} s, {r['path_m']} m, odometry {r['odometry']['rmse_cm']} cm, wall {time.time() - w:.0f} s")
for c in cases:
    u = CameraCalibration.of(c.m._cameras[0].use).minus(true) * DISPLAY_UNITS
    e = np.array([x[1:4] for x in c.rows if x[5]])
    st = c.m.status()["0"]
    print(f"{c.name:22s}: off by {np.round(np.median(e[:, 0]), 2) if len(e) else None} deg median, {np.round(e[:, 0].max(), 2) if len(e) else None} max; adopted {[x['change'] for x in st['adopted']]}; in use: off by "
          f"{np.linalg.norm(u[:3]):.2f} deg, {u[6]:+.1f} ms; state {st['state']}, finding {st.get('finding')}, reasons {st.get('reasons')}, keyframes {st['keyframes']}, problem {st['problem']}")
