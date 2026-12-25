import sys, runpy, numpy as np
sys.argv = ["x", sys.argv[1], "0"]
g = runpy.run_path("/tmp/claude-0/s/952302915169/scratchpad/review2/nav/hall_search.py")
sim = g["sim"]
from realtime.semantic_memory.coverage import surfaces
s = sim.search
state, esdf, origin = s._snapshot()
cell = sim.core.grid.cell
all_ = sim.to_world  # map -> world
def W(p): return np.array([sim.to_world(q) for q in p])
every = W(surfaces(state, origin, cell))
looked = s.map.things.looked.mask(state.shape, origin, s._looked_since)
rest = W(surfaces(state, origin, cell, looked))
seen = W(s.map.things.looked.xy)
for name, p in (("all", every), ("unseen", rest), ("looked", seen)):
    print(name, len(p), np.histogram(p[:, 0], bins=np.arange(-4.5, 5, 1.0)))
free = np.argwhere(state == 1)
f = W((free[:, ::-1] + 0.5) * cell + origin)
print("free x range", f[:, 0].min(), f[:, 0].max(), "max clearance of free cells", esdf[state == 1].max())
v = sim.core.front.snapshot.local
print("local map origin", v.grid_origin, "robot", sim.core.front.body_pose(sim.robot.t)[0][:2, 3], "T_true_map", np.round(sim.T_true_map, 3).tolist())
ys, xs = np.nonzero(v.state)
st = v.state[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
print("columns are x from", v.grid_origin[0] + xs.min() * cell)
for row in st[::-1][::1]:
    print("".join(".o#D"[c] for c in row[::2]))
g = v.ground
print("ground min/max", np.nanmin(g), np.nanmax(g))
