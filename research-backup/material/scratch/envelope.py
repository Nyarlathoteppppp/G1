"""Horizontal envelope of the simulated robot in its heading frame, over a walk with turns."""
import sys, numpy as np, mujoco; sys.path.insert(0, '/home/user/G1')
from realtime.simulation.robot import G1Robot
from realtime.simulation.world import World
w = World(name='empty', start=(0., 0., 0.), goal=None); w.floor(-20, -20, 20, 20)
r = G1Robot(w); m, d = r.model, r.data
verts = {}
for g in range(m.ngeom):
    b = m.body(m.geom_bodyid[g]).name
    if b in ('world', '') or b.startswith('walker'): continue
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        i = m.geom_dataid[g]; a, n = m.mesh_vertadr[i], m.mesh_vertnum[i]; v = m.mesh_vert[a:a + n]
        verts[g] = v[:: max(1, n // 200)]
    else:
        s = m.geom_size[g]; k = max(s[0], 1e-3); verts[g] = np.array([[x, y, z] for x in (-s[0], s[0]) for y in (-s[1] if s[1] else -k, s[1] or k) for z in (-(s[2] or k), s[2] or k)])
con = {g: bool(m.geom_contype[g] or m.geom_conaffinity[g]) for g in verts}
pts = {}
for i in range(6000):
    t = i * r.dt; r.command = np.array([0.5 if t > 3 else 0, 0, 0.5 * np.sin(t) if t > 6 else 0.0]); r.step()
    if i % 50 or t < 2: continue
    x, y, yaw = r.pose(); c, s = np.cos(yaw), np.sin(yaw)
    for g, v in verts.items():
        p = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]; q = p[:, :2] - [x, y]
        pts.setdefault((m.body(m.geom_bodyid[g]).name, con[g]), []).append(np.column_stack([c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1], p[:, 2]]))
for k, v in sorted(pts.items()):
    v = np.concatenate(v); print(f"{k[0]:28s} contact={k[1]} x [{v[:,0].min():+.3f} {v[:,0].max():+.3f}] y [{v[:,1].min():+.3f} {v[:,1].max():+.3f}] z [{v[:,2].min():.2f} {v[:,2].max():.2f}]")
allp = np.concatenate([np.concatenate(v) for k, v in pts.items() if k[1]] or [np.zeros((1, 3))]); np.save('/tmp/claude-0/s/952302915169/scratchpad/envelope.npy', allp.astype(np.float32))
print('all contact', allp.min(0), allp.max(0)); a = np.degrees(np.arctan2(allp[:, 1], allp[:, 0])); rr = np.hypot(allp[:, 0], allp[:, 1])
print({int(k): round(float(rr[(a >= k) & (a < k + 15)].max()), 3) for k in range(-180, 180, 15) if ((a >= k) & (a < k + 15)).any()})
