"""Lock-step simulation: is a correct calibration left alone, is a wrong one adopted correctly, in places with little to see or with people.
usage: sim_adopt.py SCENE SEED SECONDS CAMERA [size W H] [--error DEG:CM:MS] [--tour x,y ...]
The walk is fed to several monitors with different beliefs about the camera."""
import argparse, json, sys, time
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig
from realtime.runtime.messages import PoseHistory
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES

ap = argparse.ArgumentParser()
ap.add_argument("scene"); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--seconds", type=float, default=90)
ap.add_argument("--camera", default="forward"); ap.add_argument("--size", type=int, nargs=2, default=(320, 240))
ap.add_argument("--error", action="append", default=[]); ap.add_argument("--tour", action="append", default=[]); ap.add_argument("--rest", type=float, default=4.0)
ap.add_argument("--readout", type=float, default=0.0, help="true rolling shutter; the file says 0")
a = ap.parse_args()
world = SCENES[a.scene]()
tour = [tuple(map(float, t.split(","))) for t in a.tour]
if tour:
    world.goal = (*tour[0], None)
sim = ClosedLoop(world, RunConfig(a.seed, a.seconds, camera=a.camera, camera_size=tuple(a.size), tour=tuple(tour[1:]), rest=a.rest))
if a.readout:
    from dataclasses import replace
    sim.camera.truth = replace(sim.camera.truth, readout_time=a.readout)
model, true = sim.camera.model, CameraCalibration.of(sim.camera.model)
class Case:
    def __init__(self, name):
        self.name, self.said, self.rows, self.poses = name, [], [], PoseHistory(30.0)
        e = [float(v) for v in name.split(":")]
        self.belief = true.plus(-injection(*e)).apply(model)
        self.m = CameraMonitor(self.poses, MonitorConfig(adopt=True), say=lambda s: (self.said.append((round(sim.robot.t, 1), s)), print(f"[{name}] {sim.robot.t:.1f}: {s}", flush=True)))
    def packet(self, p):
        self.poses.add(p.trajectory); self.m.on_scan(p)
        if self.m.step():
            c = self.m._cameras.get(0)
            if c is not None and c.status is not None:
                e = c.status.calibration.minus(true) * DISPLAY_UNITS
                self.rows.append((c.t, np.linalg.norm(e[:3]), np.linalg.norm(e[3:6]), e[6], c.status.health.value, c.found, bool(c.tracker and c.tracker.settled), bool(c.tracker and c.tracker.lost)))
cases = [Case(n) for n in ["0:0:0", *a.error]]
core = sim.core.map
on_packet = core.on_packet
def packet(p):
    for c in cases: c.packet(p)
    return on_packet(p)
def image(k, cam, im, t):
    for c in cases: c.m.offer_image(0, c.belief, im, t)
core.on_packet, core.offer_image = packet, image
w = time.time(); r = sim.run()
print("wall", round(time.time() - w), "s", {k: r[k] for k in ("success", "mode", "time_s", "path_m", "map_error_cm")}, "odometry", r["odometry"])
for c in cases:
    s = c.m.status().get("0")
    u = CameraCalibration.of(c.m._cameras[0].use).minus(true) * DISPLAY_UNITS
    e = np.array([x[1:4] for x in c.rows if x[6]])
    print(f"case {c.name}: {json.dumps(s)}")
    print("   settled estimates: rot p50/max", np.round([np.median(e[:, 0]), e[:, 0].max()], 2) if len(e) else None, "ms p5/p50/p95", np.round(np.percentile(e[:, 2], [5, 50, 95]), 1) if len(e) else None,
          "| lost seen", sum(x[7] for x in c.rows), "| in use at the end: deg", round(float(np.linalg.norm(u[:3])), 2), "cm", np.round(u[3:6], 1), "ms", round(float(u[6]), 1))
