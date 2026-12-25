"""CameraMonitor on REAL images and scans (public GrandTour recording, ANYmal, MID-360, dataset calibration = exact), unchanged code. Into the pictures dark
hands are painted, as a humanoid sees its own hands when it walks or carries something. Question: does the monitor raise a false alarm?
usage: real_hands.py MISSION CAMERA SECONDS START"""
import json, sys, time
import cv2
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig, make_tracker
from realtime.runtime.front import FrontEnd
from realtime.runtime.messages import PoseHistory
from realtime.sensors.camera_utils import scaled
from realtime.sensors.grandtour import GrandTourMission
from realtime.visualization.demo import grandtour_core

root, name, seconds, start = sys.argv[1], sys.argv[2], float(sys.argv[3]), int(sys.argv[4])
mission = GrandTourMission(root)
front: FrontEnd = grandtour_core(mission).front
cam = scaled(mission.camera(name), 0.5)
ref, W, H = CameraCalibration.of(cam), cam.width, cam.height
stamps, imu = mission.image_stamps(name), mission.imu()
g = cv2.GaussianBlur(np.random.default_rng(0).uniform(0, 255, (H, W, 3)).astype(np.float32), (0, 0), 0.0125 * W)
hull = np.clip((g - g.mean()) * 0.6 + 48, 0, 255).astype(np.uint8)
def corners(im, share, swing, t):
    mask, h = np.zeros((H, W), np.uint8), 0.42 * H
    w = share * W * H / (2 * 0.75 * h)
    for side, phase in ((0, 0.0), (1, np.pi)):
        d = swing * H * np.sin(2 * np.pi * t + phase)
        x = np.array([-5, w, 0.7 * w, 0.25 * w, -5]); y = np.array([H + 60, H + 60, H - 0.8 * h + d, H - h + d, H - 0.7 * h + d])
        cv2.fillPoly(mask, [np.column_stack([W - x if side else x, y]).astype(np.int32)], 1)
    out = im.copy(); out[mask > 0] = hull[mask > 0]; return out
def arms(im, share, t):
    mask = np.zeros((H, W), np.uint8); w = share * W * H / (2 * 0.55 * H)
    for s in (0.22, 0.78):
        x, y = s * W, 0.45 * H
        cv2.fillPoly(mask, [np.array([[x - w / 2, H + 40], [x + w / 2, H + 40], [x + w / 2.6, y], [x - w / 2.6, y]], np.int32)], 1)
    out = im.copy(); out[mask > 0] = hull[mask > 0]; return out
VIEWS = {"clean": lambda im, t: im, "hands 4 % swinging": lambda im, t: corners(im, 0.04, 0.06, t), "hands 8 % swinging": lambda im, t: corners(im, 0.08, 0.06, t), "arms 15 %": lambda im, t: arms(im, 0.15, t)}
now, begin = [0.0], [0.0]
class Case:
    def __init__(self, text, error=0.0):
        self.cam = ref.plus(injection(error, 0, 0)).apply(cam)
        self.name, self.view, self.poses, self.rows = text, VIEWS[text.split(";")[0]], PoseHistory(30.0), []
        self.m = CameraMonitor(self.poses, MonitorConfig(adopt=True), say=lambda s: print(f"[{text}] {now[0] - begin[0]:.1f}: {s}", flush=True))
    def packet(self, p):
        self.poses.add(p.trajectory); self.m.on_scan(p)
        if self.m.step():
            c = self.m._cameras[0]
            if c.status is not None and c.tracker is not None:
                self.rows.append((c.t - begin[0], np.linalg.norm(c.status.calibration.minus(ref)[:3] * DISPLAY_UNITS[:3]), float(np.median(c.tracker._mismatch)) if c.tracker._mismatch else np.nan, c.found == "lost", c.tracker.settled))
def with_mask(view):
    """Tracker that is told which pixels show the robot: everywhere the hands can be, and a margin for the high-pass filter."""
    black, seen = np.zeros((H, W, 3), np.uint8), np.zeros((H, W), np.uint8)
    for t in np.arange(0, 1, 0.05):
        seen |= (VIEWS[view](black, t).max(2) > 0).astype(np.uint8)
    seen = cv2.dilate(seen, np.ones((2 * (W // 40) + 1,) * 2, np.uint8)) > 0
    def make(*a):
        tr = make_tracker(*a); tr.pairs.body = seen; return tr
    print(view, "masked share of the picture", round(float(seen.mean()), 3), flush=True)
    return make
cases = [Case("arms 15 %"), Case("hands 8 % swinging"), Case("arms 15 %; 0.8 deg off", 0.8)]
for c in cases:
    c.m._make = with_mask(c.name.split(";")[0])
k, i, last, wall, shown = 0, 0, -np.inf, time.time(), False
for scan in mission.scans(start, start + int(seconds * 10)):
    t = scan.t_end; begin[0] = begin[0] or t; now[0] = t
    j = int(np.searchsorted(imu[:, 0], t + 0.006)); front.on_imu(imu[k:j]); k = j
    out, packet = front.on_scan(scan)
    while i < len(stamps) and stamps[i] <= t - 0.05:
        if stamps[i] > begin[0] and stamps[i] - last >= 0.5 - 1e-6:
            last = stamps[i]
            im = cv2.resize(cv2.imread(str(mission.root / "img" / name / f"{i:06d}.jpeg"), cv2.IMREAD_COLOR), (W, H), interpolation=cv2.INTER_AREA)
            seen = [c.view(im, last) for c in cases]
            if not shown and t - begin[0] > 20:
                shown = True; cv2.imwrite("/tmp/claude-0/s/952302915169/scratchpad/review2/cam/real_hands.jpg", cv2.resize(np.hstack(seen), None, fx=0.4, fy=0.4, interpolation=cv2.INTER_AREA))
            for c, s in zip(cases, seen):
                c.m.offer_image(0, c.cam, s, float(stamps[i]))
        i += 1
    if packet is not None:
        for c in cases: c.packet(packet)
print("camera", name, W, H, "seconds", seconds, "wall", round(time.time() - wall), "s")
for c in cases:
    r = np.array(c.rows, float); s = r[:, 4] > 0
    print(f"{c.name:24s}: estimate off by {np.round(np.median(r[s, 1]), 2) if s.any() else None} deg (median after settling); median mismatch p5/p50/p95 {np.round(np.nanpercentile(r[:, 2], [5, 50, 95]), 2)} (limit 0.85); reported as lost during {100 * r[:, 3].mean():.0f} % of the keyframes; {json.dumps({k: v for k, v in c.m.status()['0'].items() if k in ('state', 'finding', 'adopted', 'keyframes')})}")
