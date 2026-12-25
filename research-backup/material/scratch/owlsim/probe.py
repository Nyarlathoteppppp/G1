"""What the real network says about rendered pictures of the simulated office. Names of the things against phrases."""
import json, sys, time
import cv2, numpy as np
sys.path.insert(0, "/home/user/G1")
from realtime.simulation.world import SCENES
from realtime.vision.open_vocabulary import Owlv2
from realtime.geometry import make, rot
from realtime import _core
O = "/tmp/claude-0/s/952302915169/scratchpad/owlsim"
w = SCENES["office"](); scene, ids = w.scene()
W, H, f = 640, 480, 320.0
v, u = np.mgrid[0:H, 0:W]
rays = np.stack([(u - W / 2) / f, (v - H / 2) / f, np.ones_like(u, float)], -1).reshape(-1, 3); rays = (rays / np.linalg.norm(rays, axis=1, keepdims=True)).astype(np.float32)
R_FLU_RDF = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
def picture(eye, target):
    d = np.array(target, float) - eye; yaw, pitch = np.arctan2(d[1], d[0]), -np.arctan2(d[2], np.hypot(d[0], d[1]))
    R = rot("z", yaw) @ rot("y", pitch) @ R_FLU_RDF
    T = np.repeat(np.column_stack([R, eye]).astype(np.float32)[None], H, 0)
    return scene.render(rays, T, W, H, 0.85, 40.0)[0]
net = Owlv2("/home/user/work/detectors/owlv2-b16", threads=2)
phrases = ["fire extinguisher", "red fire extinguisher", "red cylinder", "red object", "cardboard box", "wooden box", "potted plant", "table", "shelf", "chair", "trash can"]
texts = net.texts(phrases)
things = {i.label: i for i in w.items if i.label not in ("wall", "floor", "ceiling")}
print("things", {k: np.round(i.center, 2).tolist() for k, i in things.items()})
for name, off in (("extinguisher", (-1.2, -1.0)), ("extinguisher", (-3.5, -2.0)), ("carton", (-1.8, -0.6)), ("carton", (-4.0, -0.4)), ("plant", (-1.8, -0.5)), ("table", (-2.0, -0.6)), ("shelf", (-2.0, 0.6))):
    if name not in things: continue
    c = np.array(things[name].center); eye = np.array([c[0] + off[0], c[1] + off[1], 1.2])
    im = picture(eye, (c[0], c[1], min(c[2], 1.0))); n = f"{O}/{name}_{abs(off[0])}.png"; cv2.imwrite(n, im)
    t = time.time(); d = net.detect(im); s = d.scores(texts)
    k = s.argmax(0)
    print(name, off, f"{time.time() - t:.1f} s", len(d.boxes), "boxes;", {p: (round(float(s[k[j], j]), 2), d.boxes[k[j]].round().astype(int).tolist()) for j, p in enumerate(phrases)}, flush=True)
