"""How far from the pelvis a person's cylinder (radius 0.22 m) touches the walking robot of MuJoCo, by direction, against the discs of the planner and of the bench."""
import sys
import numpy as np, mujoco
from scipy.spatial import ConvexHull
from realtime.simulation.robot import G1Robot
from realtime.simulation.world import World
w = World(name="floor", start=(0., 0., 0.), goal=(5., 0., None)); w.floor(-20, -20, 20, 20)
r = G1Robot(w); m, d = r.model, r.data
geoms = [g for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g]) and not m.geom(g).name.startswith("item_")]
print("geoms that can touch:", len(geoms))
def verts(g):
    t = m.geom_type[g]
    if t == mujoco.mjtGeom.mjGEOM_MESH:
        k = m.geom_dataid[g]; a, n = m.mesh_vertadr[k], m.mesh_vertnum[k]; v = m.mesh_vert[a:a + n]
        return v[ConvexHull(v).vertices]
    s = m.geom_size[g]
    if t == mujoco.mjtGeom.mjGEOM_SPHERE: return np.vstack([np.eye(3), -np.eye(3)]) * s[0]
    if t == mujoco.mjtGeom.mjGEOM_CYLINDER:
        a = np.linspace(0, 2 * np.pi, 12, endpoint=False); c = np.column_stack([np.cos(a), np.sin(a)]) * s[0]
        return np.vstack([np.column_stack([c, np.full(12, h)]) for h in (-s[1], s[1])])
    raise ValueError(t)
V = {g: verts(g) for g in geoms}
names = {g: (m.mesh(m.geom_dataid[g]).name if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else m.body(m.geom_bodyid[g]).name + "_prim") for g in geoms}
TH = np.radians(np.arange(0, 360, 15)); DD = np.arange(0.0, 0.95, 0.005); R0 = 0.22
grid = DD[None, :, None] * np.stack([np.cos(TH), np.sin(TH)], 1)[:, None, :]           # directions x distances x 2
def poly_dist(P, X):
    """Distance of the points X to a convex polygon P (counter clockwise), 0 inside."""
    a, b = P, np.roll(P, -1, 0); e = b - a; L = (e ** 2).sum(1)
    rel = X[..., None, :] - a
    u = np.clip((rel * e).sum(-1) / np.maximum(L, 1e-12), 0, 1)
    dist = np.linalg.norm(rel - u[..., None] * e, axis=-1).min(-1)
    inside = ((e[:, 0] * rel[..., 1] - e[:, 1] * rel[..., 0]) >= 0).all(-1)
    return np.where(inside, 0.0, dist)
def touch():
    x, y, yaw = r.pose(); c, s = np.cos(yaw), np.sin(yaw); best, who = np.zeros(len(TH)), np.full(len(TH), -1)
    for g in geoms:
        p = V[g] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        q = (p[:, :2] - [x, y]) @ np.array([[c, -s], [s, c]])
        h = q[ConvexHull(q).vertices]
        near = np.hypot(*q.T).max() + R0
        k = poly_dist(h, grid) < R0
        reach = np.where(k.any(1), DD[k.shape[1] - 1 - np.argmax(k[:, ::-1], 1)], 0.0)
        who = np.where(reach > best, g, who); best = np.maximum(best, reach)
    return best, who
disc = np.array([(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)])
dd = np.array([[np.min(np.hypot(p[0] - disc[:, 0], p[1] - disc[:, 1]) - disc[:, 2]) - R0 for p in row] for row in grid])
disc_reach = np.array([DD[np.nonzero(row < 0)[0].max()] for row in dd])
for name, cmd in (("standing", (0, 0, 0)), ("forward .5", (.5, 0, 0)), ("back .3", (-.3, 0, 0)), ("side .3", (0, .3, 0)), ("turn .5", (0, 0, .5))):
    r.reset((0., 0., 0.)); r.command = np.zeros(3)
    while r.t < 3.0: r.step()
    r.command = np.array(cmd, float)
    while r.t < 5.0: r.step()
    S, W = [], []
    while r.t < 6.6 - 1e-9:
        for _ in range(16): r.step()
        a, b = touch(); S.append(a); W.append(b)
    S = np.array(S)
    print(f"{name}: direction deg / disc reach / body reach p5 p50 p95 max [m] / disc minus body at p50 / who")
    for i in range(0, len(TH)):
        g, n = np.unique(np.array(W)[:, i], return_counts=True)
        print(f"  {np.degrees(TH[i]):4.0f}  {disc_reach[i]:.3f}  " + " ".join(f"{v:.3f}" for v in np.percentile(S[:, i], [5, 50, 95, 100])) + f"  {disc_reach[i] - np.median(S[:, i]):+.3f}  {names[g[np.argmax(n)]]}")
