"""Body envelope from the official MJCF meshes (visual meshes = outer shell), several arm poses. Simulation geometry, not a measurement."""
import sys, numpy as np, mujoco
xml = sys.argv[1]; m = mujoco.MjModel.from_xml_path(xml); d = mujoco.MjData(m)
def pts(filter_=None):
    P = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH: continue
        b = m.body(m.geom_bodyid[g]).name
        if filter_ and not filter_(b): continue
        i = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
        P.append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    return np.vstack(P)
def setq(**k):
    mujoco.mj_resetData(m, d)
    for s in ("left", "right"):
        for n, q in (("hip_pitch", -.1), ("knee", .3), ("ankle_pitch", -.2)): d.joint(f"{s}_{n}_joint").qpos[0] = q
    for n, q in k.items(): d.joint(n + "_joint").qpos[0] = q
    mujoco.mj_forward(m, d)
poses = {"arms at joint zero (forearms forward)": {},
         "arms hanging (elbow 90deg down)": dict(left_elbow=1.5, right_elbow=1.5, left_shoulder_roll=.05, right_shoulder_roll=-.05),
         "arms relaxed, slightly out": dict(left_shoulder_roll=.25, right_shoulder_roll=-.25, left_elbow=.9, right_elbow=.9, left_shoulder_pitch=.2, right_shoulder_pitch=.2)}
for n, k in poses.items():
    setq(**k); P = pts(); z0 = P[:, 2].min(); base = d.body("pelvis").xpos
    r = np.linalg.norm(P[:, :2] - base[:2], axis=1)
    print(f"{n}: height {np.ptp(P[:,2]):.3f}  depth(x) {P[:,0].min()-base[0]:+.3f}..{P[:,0].max()-base[0]:+.3f} ({np.ptp(P[:,0]):.3f})  width(y) {np.ptp(P[:,1]):.3f}  circumscribed radius about pelvis {r.max():.3f} m")
setq(); F = pts(lambda b: b == "left_ankle_roll_link"); print("left foot mesh: length %.3f width %.3f height %.3f, heel..toe rel. ankle axis x %.3f..%.3f" % (*np.ptp(F, axis=0), F[:, 0].min() - d.body("left_ankle_roll_link").xpos[0], F[:, 0].max() - d.body("left_ankle_roll_link").xpos[0]))
A = pts(lambda b: "ankle_roll" in b); print("both feet outer width %.3f, ankle spacing %.3f" % (np.ptp(A[:, 1]), abs(d.body("left_ankle_roll_link").xpos[1] - d.body("right_ankle_roll_link").xpos[1])))
T = pts(lambda b: b in ("torso_link", "waist_yaw_link", "pelvis", "waist_roll_link")); print("torso+head+pelvis only: width %.3f depth %.3f, top above sole %.3f" % (np.ptp(T[:, 1]), np.ptp(T[:, 0]), T[:, 2].max() - pts()[:, 2].min()))
S = pts(lambda b: "shoulder" in b); print("shoulder width (outer, arms down) %.3f" % np.ptp(S[:, 1])); print("total mass %.2f kg" % m.body_mass.sum())
