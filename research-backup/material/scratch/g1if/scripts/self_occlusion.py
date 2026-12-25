"""How much of the MID-360 / D435i view does the robot's own body block?  Ray casting against the official visual meshes.
Simulation geometry only: no hands beyond the model, no cables, no clothing.  Head shell is ignored (sensors sit inside it)."""
import sys, numpy as np, mujoco
xml = sys.argv[1]; spec = mujoco.MjSpec.from_file(xml)
b = spec.body("torso_link")
def quat_rpy(r, p, y):
    q = np.zeros(4); mujoco.mju_euler2Quat(q, np.array([r, p, y]), "XYZ"); return q      # extrinsic xyz == URDF rpy
b.add_site(name="lidar", pos=[0.0002835, 0.00003, 0.428434], quat=quat_rpy(np.pi, 0.05112069379091391, 0))
b.add_site(name="cam", pos=[0.0576235, 0.01753, 0.42987], quat=quat_rpy(0, 0.8307767239493009, 0))
m = spec.compile(); d = mujoco.MjData(m)
skip = {g for g in range(m.ngeom) if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or any(k in m.mesh(m.geom_dataid[g]).name for k in ("head", "logo", "mid360", "d435"))}
for g in range(m.ngeom): m.geom_group[g] = 5 if g in skip else 0
grp = np.array([1, 0, 0, 0, 0, 0], np.uint8)
def cast(site, dirs):
    o = d.site(site).xpos.copy(); R = d.site(site).xmat.reshape(3, 3); v = dirs @ R.T
    ids = np.full(len(v), -1, np.int32); dist = np.zeros(len(v))
    mujoco.mj_multiRay(m, d, o, v.reshape(-1), grp, 1, -1, ids, dist, None, len(v), 5.0) if mujoco.mj_multiRay.__doc__.count("normal") else mujoco.mj_multiRay(m, d, o, v.reshape(-1), grp, 1, -1, ids, dist, len(v), 5.0)
    return ids, dist
r = np.random.default_rng(0); n = 40000
az = r.uniform(-np.pi, np.pi, n); s = r.uniform(np.sin(np.radians(-7)), np.sin(np.radians(52)), n); c = np.sqrt(1 - s*s); L = np.c_[c*np.cos(az), c*np.sin(az), s]
def camdirs(hf, vf):
    u, v = np.meshgrid(np.linspace(-1, 1, 160)*np.tan(np.radians(hf/2)), np.linspace(-1, 1, 100)*np.tan(np.radians(vf/2))); q = np.stack([np.ones_like(u), u, v], -1).reshape(-1, 3); return q / np.linalg.norm(q, axis=1, keepdims=True)
def pose(**k):
    mujoco.mj_resetData(m, d); d.qpos[2] = .793
    for side in ("left", "right"):
        for nme, q in (("hip_pitch", -.1), ("knee", .3), ("ankle_pitch", -.2)): d.joint(f"{side}_{nme}_joint").qpos[0] = q
    for nme, q in k.items(): d.joint(nme + "_joint").qpos[0] = q
    mujoco.mj_forward(m, d)
P = {"arms down": dict(left_elbow=1.5, right_elbow=1.5, left_shoulder_roll=.05, right_shoulder_roll=-.05),
     "arms relaxed": dict(left_shoulder_roll=.25, right_shoulder_roll=-.25, left_elbow=.9, right_elbow=.9, left_shoulder_pitch=.2, right_shoulder_pitch=.2),
     "forearms forward": {},
     "stride (hip -0.6/+0.3, knee 0.9)": dict(left_hip_pitch=-.6, left_knee=.9, right_hip_pitch=.3, left_elbow=.9, right_elbow=.9, left_shoulder_roll=.25, right_shoulder_roll=-.25)}
for name, k in P.items():
    pose(**k)
    for s_, D in (("lidar", L), ("cam", camdirs(69, 42)), ("cam", camdirs(87, 58))):
        ids, dist = cast(s_, D); h = ids >= 0; bodies = {}
        for g in ids[h]: nm = m.body(m.geom_bodyid[g]).name.replace("left_", "").replace("right_", ""); bodies[nm] = bodies.get(nm, 0) + 1
        top = ", ".join(f"{a} {100*b_/len(D):.1f}%" for a, b_ in sorted(bodies.items(), key=lambda t: -t[1])[:5])
        print(f"{name:34s} {s_:5s} n={len(D)}: self-hit {100*h.mean():5.1f}%  range " + (f"{dist[h].min():.2f}..{dist[h].max():.2f} m" if h.any() else "-") + f"  [{top}]")
