"""CameraMonitor on a public recording (GrandTour, ANYmal, MID-360 upside down, real cameras). Several monitors see the same scans and
images and differ in the calibration they are given. The odometry and the packets come from the real FrontEnd.
usage: real_monitor.py MISSION CAMERA SECONDS START CASE [CASE ...]     CASE: DEG:CM:MS[:adopt]"""
import json, sys, time
import cv2
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig
from realtime.runtime.front import FrontEnd
from realtime.runtime.messages import PoseHistory
from realtime.sensors.camera_utils import scaled
from realtime.sensors.grandtour import GrandTourMission
from realtime.visualization.demo import grandtour_core

root, name, seconds, start = sys.argv[1], sys.argv[2], float(sys.argv[3]), int(sys.argv[4])
mission = GrandTourMission(root)
core = grandtour_core(mission)
front: FrontEnd = core.front
full = mission.camera(name)
cam = scaled(full, 0.5)
ref = CameraCalibration.of(cam)
stamps, imu = mission.image_stamps(name), mission.imu()
print("camera", name, full.width, full.height, full.model, "readout", full.readout_time, "images", len(stamps), "span", round(stamps[-1] - stamps[0], 1), flush=True)

class Case:
    def __init__(self, text):
        p = text.split(":")
        self.name, e = text, tuple(float(v) for v in p[:3])
        self.belief = ref.plus(injection(*e)).apply(cam)
        self.said, self.rows = [], []
        self.poses = PoseHistory(30.0)
        self.m = CameraMonitor(self.poses, MonitorConfig(adopt="adopt" in p), say=self.say)
        self.used = self.belief
    def say(self, text):
        self.said.append((round(now[0] - begin[0], 1), text))
        print(f"[{self.name}] {now[0] - begin[0]:.1f}: {text}", flush=True)
    def packet(self, p):
        self.poses.add(p.trajectory)
        self.m.on_scan(p)
        if self.m.step():
            c = self.m._cameras[0]
            if c.status is not None:
                e = c.status.calibration.minus(ref) * DISPLAY_UNITS
                u = CameraCalibration.of(c.use).minus(ref) * DISPLAY_UNITS
                self.rows.append((c.t - begin[0], *e, *(c.status.sigma * DISPLAY_UNITS), *u, c.status.health.value, c.found, c.tracker is not None and c.tracker.settled))
    def image(self, im, t):
        self.m.offer_image(0, self.belief, im, t)

now, begin = [0.0], [0.0]
cases = [Case(x) for x in sys.argv[5:]]
k, i, last = 0, 0, -np.inf
wall = time.time()
trust = 0
for scan in mission.scans(start, start + int(seconds * 10)):
    t = scan.t_end
    begin[0] = begin[0] or t
    now[0] = t
    j = int(np.searchsorted(imu[:, 0], t + 0.006))
    front.on_imu(imu[k:j]); k = j
    out, packet = front.on_scan(scan)
    while i < len(stamps) and stamps[i] <= t - 0.05:
        if stamps[i] > begin[0] and stamps[i] - last >= 0.5 - 1e-6:
            last = stamps[i]
            im = cv2.imread(str(mission.root / "img" / name / f"{i:06d}.jpeg"), cv2.IMREAD_COLOR)
            im = cv2.resize(im, (cam.width, cam.height), interpolation=cv2.INTER_AREA)
            for c in cases:
                c.image(im, float(stamps[i]))
        i += 1
    if packet is not None:
        trust += not packet.trusted
        for c in cases:
            c.packet(packet)
print("wall", round(time.time() - wall), "s; untrusted packets", trust)
for c in cases:
    s = c.m.status()["0"]
    print(c.name, json.dumps(s))
    r = c.rows
    e = np.array([x[1:8] for x in r])
    rot = np.linalg.norm(e[:, :3], axis=1)
    tt = np.array([x[0] for x in r])
    settled = np.array([x[-1] for x in r])
    use = np.array([x[17:24] for x in r])
    print("   estimate error after settling: rot deg p50/p95/max", np.round(np.percentile(rot[settled], [50, 95, 100]), 2) if settled.any() else None,
          "time ms p5/p50/p95", np.round(np.percentile(e[settled, 6], [5, 50, 95]), 1) if settled.any() else None,
          "states", {h: sum(x[-3] == h for x in r) for h in {x[-3] for x in r}}, "found", {str(h): sum(x[-2] == h for x in r) for h in {x[-2] for x in r}})
    print("   error of the calibration in use at the end: deg", np.round(np.linalg.norm(use[-1, :3]), 3), "cm", np.round(use[-1, 3:6], 2), "ms", np.round(use[-1, 6], 2))
np.savez(f"/tmp/claude-0/s/952302915169/scratchpad/review2/cam/real_{name}_{start}.npz", **{f"c{n}": np.array([[float(v) for v in x[:25]] for x in c.rows]) for n, c in enumerate(cases)})
