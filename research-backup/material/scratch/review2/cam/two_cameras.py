"""Lock-step simulation with TWO cameras in one mapping process (forward and the factory one that looks at the floor), unchanged code. The first one is right,
the second one is knocked by 0.8 deg and 10 ms (so it alone has to be corrected), or the other way round; colour map, stored maps and the monitor see both.
usage: two_cameras.py SEED WRONG(0|1) [SECONDS]"""
import json, sys, time
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.sensors.camera_file import named_camera
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.sensors import SimCamera
from realtime.simulation.world import SCENES

seed, wrong, seconds = int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else 100.0
world = SCENES["office"]()
tour = ((10.8, -2.4), (5.5, -2.1), (0.0, 0.0))
sim = ClosedLoop(world, RunConfig(seed, seconds, camera="forward", camera_size=(320, 240), camera_monitor="adopt", tour=tour, rest=4.0))
second = SimCamera(named_camera("factory", (320, 240)), np.random.default_rng(99))
cams = [sim.camera, second]
cams[wrong].move(injection(0.8, 0.0, 10.0))
core, offer = sim.core, sim.core.offer_image
last = [None]
def both(k, cam, im, t):
    offer(0, cam, im, t)
    te = t + sim.camera.truth.time_offset                       # when the first picture was exposed; the second one 20 ms earlier
    image, _ = second.capture(sim.scene, sim.history, te - 0.02)
    offer(1, second.model, image, second.stamp(te - 0.02))
core.offer_image = both
w = time.time(); r = sim.run()
s = core.map.monitor.status()
print(f"wrong camera {wrong}; {r['time_s']} s, {r['path_m']} m, colored {r['core']['colored']} of {r['core']['color_voxels']}, wall {time.time() - w:.0f} s, collisions {r['collisions']}")
for k in (0, 1):
    c = core.map.monitor._cameras[k]
    u = CameraCalibration.of(c.use).minus(CameraCalibration.of(cams[k].truth)) * DISPLAY_UNITS
    print(f"camera {k} {s[str(k)]['name']}: adopted {[x['change'] for x in s[str(k)]['adopted']]}, in use at the end: off by {np.linalg.norm(u[:3]):.2f} deg, {np.linalg.norm(u[3:6]):.1f} cm, {u[6]:+.1f} ms; state {s[str(k)]['state']}, keyframes {s[str(k)]['keyframes']}, replaced {s[str(k)]['replaced']}, problem {s[str(k)]['problem']}")
