import os, sys, time
os.environ["MUJOCO_GL"] = sys.argv[1]
import mujoco, numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
sim = ClosedLoop(SCENES["office"](), RunConfig(0, 5.0))
m, d = sim.robot.model, sim.robot.data
print(m.nmesh, m.ngeom, m.vis.global_.offwidth, m.vis.global_.offheight)
m.vis.global_.offwidth, m.vis.global_.offheight = 1920, 1080
r = mujoco.Renderer(m, 540, 960)
cam = mujoco.MjvCamera(); cam.lookat[:] = [0.6, 0, 0.7]; cam.distance = 3.2; cam.azimuth = 150; cam.elevation = -18
mujoco.mj_forward(m, d)
t = time.time(); r.update_scene(d, cam); im = r.render(); print("ms", 1e3 * (time.time() - t), im.shape, im.mean())
import cv2; cv2.imwrite(sys.argv[2], im[:, :, ::-1])
