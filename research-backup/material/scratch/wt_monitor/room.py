"""Timeline of the monitor in the recording of the tests. Scratch only."""
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS
from realtime.runtime.camera_monitor import *
from realtime.tests.test_camera_monitor import *
np.set_printoptions(precision=2, suppress=True, linewidth=200)
room, walk, rng, rec = Room(), Walk(), np.random.default_rng(1), []
for k in range(1, int(END * 10) + 1):
    t = 0.1 * k
    if k % 5 == 2:
        image = room.render(CAMERA, walk.pose(t) @ TRUE.T_imu_cam) + rng.normal(0, 1.5, (CAMERA.height, CAMERA.width))
        rec.append((t, None, np.clip(image, 0, 255).astype(np.uint8)))
    rec.append((t, scan(walk, t, np.r_[person(walk, t, rng), room.cloud(rng, 1500)], range(400)), None))
for cam in (TRUE.apply(CAMERA), WRONG):
    poses, now = PoseHistory(30.0), [0]
    m = CameraMonitor(poses, MonitorConfig(adopt=True, adopt_after=10), say=lambda s: print(round(now[0], 1), s))
    last = 0
    for t, p, image in rec:
        now[0] = t
        if p is None: m.offer_image(0, cam, image, t - TRUE.time_offset); continue
        poses.add(p.trajectory); m.on_scan(p); m.step()
        c = m._cameras.get(0)
        if c and c.keyframes > last:
            last = c.keyframes
            if last % 4 == 0 and c.status:
                e = c.status.calibration.minus(TRUE) * DISPLAY_UNITS
                print(f"{c.t:6.1f} L{c.tracker.level} {c.status.health.value:10s} settled {c.tracker.settled} err {e[:7]} sigma {(c.status.sigma * DISPLAY_UNITS)[:7]} found {c.found}")
