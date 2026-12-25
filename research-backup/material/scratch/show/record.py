"""Records one closed loop in the simulated office for pictures: poses of all joints, state of the task and the map as it is once a second.
record.py OUT SEED find|goal|explore [SCENE]"""
import json, sys, time
import cv2, numpy as np
from realtime.semantic_memory.depth import ViewConfig
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector
from realtime.simulation.world import SCENES
from realtime.visualization.render import linear_to_srgb8

out, seed, what = sys.argv[1], int(sys.argv[2]), sys.argv[3]
scene = sys.argv[4] if len(sys.argv) > 4 else "office"
world = SCENES[scene]()
find = world.target if what == "find" else ""
sim = ClosedLoop(world, RunConfig(seed, 240.0, camera="forward", camera_size=(640, 480), find=find, explore=what == "explore"),
                 detector=SimDetector(DetectorConfig(), seed, ViewConfig(patch=16)) if find else None)
states, maps, pictures, walkers = [], [], [], []
expose = sim.camera.capture

def capture(scene_, history, t):
    r = expose(scene_, history, t)
    if not pictures or t - pictures[-1][0] > 0.19:
        pictures.append((t, cv2.imencode(".jpg", np.asarray(r[0]), [cv2.IMWRITE_JPEG_QUALITY, 88])[1].copy()))
    return r

sim.camera.capture = capture

def fast():
    c, t = sim.core, sim.robot.t
    p, s = c.map.planner.path, sim.search
    T = sim.T_true_map
    states.append(dict(t=t, q=sim.robot.data.qpos.copy(), mode=c.nav.mode.value, search=None if s is None else s.state.value,
                       path=None if p is None else np.asarray(p, np.float32).copy(), T=None if T is None else np.asarray(T).copy(),
                       target=None if s is None or s.target is None else np.asarray(s.target.position, float).copy(),
                       looked=None if s is None else float(s.looked_at), walked=sim.path_length))
    walkers.append([w.position().copy() for w in world.walkers])

def slow():
    d = sim.core.color.extract(min_hits=2)
    maps.append((sim.robot.t, np.asarray(d["xyz"], np.float32).copy(), linear_to_srgb8(np.asarray(d["rgb"])), np.minimum(np.asarray(d["views"]), 255).astype(np.uint8)))

sim.every(0.05, 0.05, fast)
sim.every(1.0, 1.0, slow)
t0 = time.time()
r = sim.run(); fast(); slow()
print(json.dumps({k: v for k, v in r.items() if k not in ("trace",)}, default=str)[:3000], flush=True)
print("wall", round(time.time() - t0), "s", len(states), "states", len(maps), "maps", len(pictures), "pictures")
np.save(out, np.array([dict(states=states, maps=maps, pictures=pictures, walkers=walkers, report=json.loads(json.dumps(r, default=str)))], dtype=object), allow_pickle=True)
