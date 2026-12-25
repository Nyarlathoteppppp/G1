"""Lock-step simulation (closed loop, real FrontEnd + CameraMonitor, unchanged code): the camera calibration is EXACT. The robot walks to and fro
in the blank corridor, where LiDAR does not see the motion along it and the odometry leans on the joint angles.
Cases: the monitor as it is, with a correct and with a wrong calibration, and the same with the proposed fix (scans of which the odometry itself says
that the position has become uncertain are treated like untrusted ones).
usage: corridor_adopt.py SEED [--scene corridor] [--legs 0.91] [--seconds 130]      --legs: ratio of the leg speed to the true one; 0.91 is the median that
BENCHMARKS.md gives for the real G1 (10 s windows, P5/P50/P95 = 0.74/0.91/1.08)"""
import argparse, json, time
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig
from realtime.runtime.messages import PoseHistory
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES

ap = argparse.ArgumentParser()
ap.add_argument("seed", type=int); ap.add_argument("--scene", default="corridor"); ap.add_argument("--legs", type=float, default=1.0)
ap.add_argument("--seconds", type=float, default=130.0); ap.add_argument("--rest", type=float, default=4.0); ap.add_argument("--camera", default="forward")
ap.add_argument("--tour", action="append", default=[]); ap.add_argument("--size", type=int, nargs=2, default=(320, 240))
a = ap.parse_args()
tour = [tuple(map(float, t.split(","))) for t in a.tour] or [(10.0, 0.0), (2.0, 0.0)] * 5
world = SCENES[a.scene](); world.goal = (*tour[0], None)
sim = ClosedLoop(world, RunConfig(a.seed, a.seconds, camera=a.camera, camera_size=tuple(a.size), tour=tuple(tour[1:]), rest=a.rest))
model, true = sim.camera.model, CameraCalibration.of(sim.camera.model)
if a.legs != 1.0:
    feet = sim.core.on_feet
    sim.core.on_feet = lambda t, p, *v: feet(t, a.legs * np.asarray(p), *v)

class Fixed(CameraMonitor):
    """Proposed fix: poses that the odometry itself calls uncertain are not compared."""
    GROWTH = 0.02                       # [m] within the scans that are kept
    def on_scan(self, p):
        self._past = [s for s in getattr(self, "_past", []) if p.t - s[0] < 2.3] + [(p.t, p.sigma ** 2)]
        if p.sigma ** 2 - min(s[1] for s in self._past) > self.GROWTH ** 2:
            from dataclasses import replace
            p = replace(p, trusted=False)
        super().on_scan(p)

class Case:
    def __init__(self, name, error, kind):
        self.name, self.said, self.rows, self.poses, self.adopted = name, [], [], PoseHistory(30.0), []
        self.belief = true.plus(-injection(*error)).apply(model)
        self.m = kind(self.poses, MonitorConfig(adopt=True), say=self.say)
    def say(self, s):
        self.said.append((round(sim.robot.t, 1), s)); print(f"[{self.name}] {sim.robot.t:.1f}: {s}", flush=True)
    def packet(self, p):
        self.poses.add(p.trajectory); self.m.on_scan(p)
        if self.m.step():
            c = self.m._cameras.get(0)
            if c is not None and c.status is not None:
                e = c.status.calibration.minus(true) * DISPLAY_UNITS
                self.rows.append((c.t, np.linalg.norm(e[:3]), np.linalg.norm(e[3:6]), e[6], c.status.health.value, c.found, bool(c.tracker and c.tracker.settled)))
cases = [Case("as it is, calibration right", (0, 0, 0), CameraMonitor), Case("as it is, 0.8 deg wrong", (0.8, 0, 0), CameraMonitor),
         Case("fixed, calibration right", (0, 0, 0), Fixed), Case("fixed, 0.8 deg wrong", (0.8, 0, 0), Fixed)]
core, sig = sim.core.map, []
on_packet = core.on_packet
def packet(p):
    sig.append((p.t, p.sigma, p.trusted))
    for c in cases: c.packet(p)
    return on_packet(p)
def image(k, cam, im, t):
    for c in cases: c.m.offer_image(0, c.belief, im, t)
core.on_packet, core.offer_image = packet, image
w = time.time(); r = sim.run()
s = np.array(sig)
print(f"scene {a.scene}, seed {a.seed}, leg speed ratio {a.legs}, {r['time_s']} s, {r['path_m']} m, odometry {r['odometry']['rmse_cm']} cm rms, {r['odometry']['rot_rmse_deg']} deg rms; "
      f"sigma of the odometry grows from {s[0, 1]:.3f} to {s[-1, 1]:.3f} m, untrusted scans {int((s[:, 2] == 0).sum())} of {len(s)}, wall {time.time() - w:.0f} s")
for c in cases:
    k = c.m._cameras[0]; u = CameraCalibration.of(k.use).minus(true) * DISPLAY_UNITS
    e = np.array([x[1:4] for x in c.rows if x[6]])
    st = c.m.status()["0"]
    print(f"{c.name:30s}: estimate off by {np.round(np.median(e[:, 0]), 2) if len(e) else None} deg (median), {np.round(e[:, 0].max(), 2) if len(e) else None} (max) after settling; adopted {[x['change'] for x in st['adopted']]}; "
          f"in use at the end: off by {np.linalg.norm(u[:3]):.2f} deg, {np.linalg.norm(u[3:6]):.1f} cm, {u[6]:+.1f} ms; state {st['state']}, finding {st.get('finding')}, keyframes {st['keyframes']}")
