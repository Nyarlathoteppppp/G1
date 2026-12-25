"""Records what the mapping half receives during one simulated walk: ScanPacket buffers and images. Simulation.
usage: record.py OUT.pkl WIDTH HEIGHT SECONDS RATE [scene] [seed]"""
import pickle, sys, time
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES

out, w, h, seconds, rate = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
scene = sys.argv[6] if len(sys.argv) > 6 else "office"
seed = int(sys.argv[7]) if len(sys.argv) > 7 else 3
TOUR = [(11.3, 2.4), (10.8, -2.4), (5.5, -2.1), (0.0, 0.0), (0.2, 2.4), (5.0, 2.9), (6.8, 0.6), (11.5, -2.4), (11.8, 0.0)]
world = SCENES[scene]()
if scene == "office":
    world.goal = (*TOUR[0], None)
sim = ClosedLoop(world, RunConfig(seed, seconds, camera="forward", camera_size=(w, h), camera_rate=rate, tour=tuple(TOUR[1:]) if scene == "office" else ()))
log, m = [], sim.core.map
on_packet, offer = m.on_packet, m.offer_image
def packet(p):
    log.append(("scan", sim.robot.t, p.buffer().copy()))
    return on_packet(p)
def image(k, cam, im, t):
    log.append(("image", sim.robot.t, t, im.copy()))
    return offer(k, cam, im, t)
m.on_packet, m.offer_image = packet, image
t = time.time()
r = sim.run()
pickle.dump({"cam": sim.camera.model, "log": log}, open(out, "wb"), protocol=4)
print(out, len(log), "events", round(time.time() - t, 1), "s wall;", r["time_s"], "s simulated; path", r["path_m"], "m")
