import sys; sys.path.insert(0, "/home/user/G1"); sys.path.insert(0, "/home/user/G1/realtime/tests")
import numpy as np
import test_near_field as T
from realtime.simulation.world import World
w = T.hall().box(0.55, -0.2, 0.0, 0.75, 0.2, 0.12)
def show(local, y=0.0):
    row = [(round(x, 3), int(T.at(local.state, local, x, y)), round(float(T.at(local.ground, local, x, y)), 3)) for x in np.arange(0.225, 1.4, 0.05)]
    print(" ".join(f"{x}:{s}/{g}" for x, s, g in row))
b, d = T.look(w, depth=False), T.look(w)
show(b); show(d); print(len(d.near_index)); 
o = d.occupied_voxels(); m = (np.abs(o[:, 1]) < .03) & (o[:, 0] > .2) & (o[:, 0] < 1.0); print(np.round(o[m], 3))
w = World(name="edge").floor(-8, -8, 0.6, 8).box(0.6, -8, -0.5, 8, 8, -0.4)
b, d = T.look(w, depth=False), T.look(w)
show(b); show(d)
