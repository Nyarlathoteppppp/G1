"""Records what the mapping half receives in one lock-step run: packets, images, background calls. Scratch only."""
import argparse, json, pickle, time, zlib
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES

TOURS = {
    "office": [(11.3, 2.4), (10.8, -2.4), (5.5, -2.1), (0.0, 0.0), (0.2, 2.4), (5.0, 2.9), (6.8, 0.6), (11.5, -2.4), (11.8, 0.0)],
    "crossing": [(10.0, 0.0), (5.0, 3.6), (0.0, 0.0), (5.0, -3.6), (10.0, 0.0), (5.0, 0.0)],
}
ap = argparse.ArgumentParser()
ap.add_argument("scene"); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--camera", default="forward")
ap.add_argument("--size", type=int, nargs=2, default=(320, 240)); ap.add_argument("--max-time", type=float, default=120)
ap.add_argument("--error", type=float, nargs=4, default=()); ap.add_argument("--explore", action="store_true"); ap.add_argument("--out", required=True)
ap.add_argument("--rest", type=float, default=3.0); ap.add_argument("--rate", type=float, default=5.0)
a = ap.parse_args()
w = SCENES[a.scene]()
tour = TOURS.get(a.scene, []) if not a.explore else []
if tour:
    w.goal = (*tour[0], None)
sim = ClosedLoop(w, RunConfig(a.seed, a.max_time, camera=a.camera, camera_size=tuple(a.size), camera_rate=a.rate, camera_error=tuple(a.error), explore=a.explore,
                              tour=tuple(tour[1:]), rest=a.rest, progress=True))
f = open(a.out, "wb")
m = sim.core.map
p0, i0, b0 = m.on_packet, m.offer_image, m.background

def packet(p):
    pickle.dump(("packet", sim.robot.t, zlib.compress(p.buffer().tobytes(), 1)), f, -1)
    return p0(p)
def image(k, cam, im, t, **kw):
    pickle.dump(("image", sim.robot.t, t, im.copy()), f, -1)
    return i0(k, cam, im, t, **kw)
def background(now):
    pickle.dump(("background", now), f, -1)
    return b0(now)
m.on_packet, m.offer_image, m.background = packet, image, background
rep = sim.run()
pickle.dump(("end", {"T_true_odom": sim.T_true_odom, "T_true_map": sim.T_true_map, "T_map_odom": sim.core.backend.T_map_odom, "report": rep, "camera": a.camera, "size": tuple(a.size), "error": tuple(a.error)}), f, -1)
f.close()
print(json.dumps(rep, default=str))
