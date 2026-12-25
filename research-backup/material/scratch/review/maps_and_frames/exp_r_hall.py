"""R: a stored map without any upright structure within 25 m of its keyframes (middle of a large hall, open square)."""
import shutil, sys, os, traceback, resource
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
resource.setrlimit(resource.RLIMIT_AS, (4 << 30, 4 << 30))
def hall(r=31.0):
    w = World(name="hall")
    w.floor(-r, -r, r, r).wall(-r, -r, r, -r, h=8.0).wall(-r, r, r, r, h=8.0).wall(-r, -r, -r, r, h=8.0).wall(r, -r, r, r, h=8.0)
    return w
import inspect
print("wall signature", inspect.signature(World.wall))
ps, truth = cached("hall", lambda: packets_of(walk(hall(), 11.0, speed=0.6, start=(-2.0, 0.0), seed=31), 1.0))
print("packets", len(ps), "trusted", sum(p.trusted for p in ps), "farthest point", round(max(float(np.linalg.norm(p.points, axis=1).max()) for p in ps[-5:]), 1), "m, sigma", round(ps[-1].sigma, 3))
cfg = g1.core_config()
m = MapServer(cfg)
for k, p in enumerate(ps): m.on_packet(p); m.background(p.t)
print("keyframes", len(m.backend.keyframes), "voxels", len(m.color))
print("upright points per keyframe:", [len(m.backend._structure(transform(__import__('realtime.mapping.backend', fromlist=['_level'])._level(k.T_map_imu), k.points()), m.backend._ground_height(transform(__import__('realtime.mapping.backend', fromlist=['_level'])._level(k.T_map_imu), k.points())))) for k in m.backend.keyframes])
print("-- the odometry starts anew at the same place")
try:
    for k, p in enumerate(shifted(ps[20:], 2.0, np.eye(4), 100.0)):
        m.on_packet(p); m.background(1000 + 0.5 * k)
    print("no error; localised", m.joined, [(o.searches, o.refused) for o in m.stored])
except Exception as e:
    print("   mapping loop ends after", k + 1, "scans:", "".join(traceback.format_exception(e)[-3:]))
