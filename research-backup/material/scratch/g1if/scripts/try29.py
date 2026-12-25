import sys, math
sys.path.insert(0, sys.argv[1])
import numpy as np, mujoco
from g1_sim import G1Walker
pol = sys.argv[2]; U = sys.argv[3]
models = {"ros_29dof_rev_1_0": U + "/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.xml", "mujoco_29dof": U + "/unitree_mujoco/unitree_robots/g1/scene_29dof.xml"}
for name, xml in models.items():
    for dt, dec, arm, damp, integ, lockw in [(.002,10,None,None,None,0),(.001,20,None,None,None,0),(.0005,40,None,None,None,0),(.002,10,.01,.001,None,0),(.002,10,.03,None,None,0),(.002,10,.01,.001,"implicitfast",0),(.002,10,.01,.001,"implicitfast",1)]:
        W = G1Walker(xml, pol, False, dt, dec); m = W.m
        if arm is not None: m.dof_armature[6:] = np.maximum(m.dof_armature[6:], arm)
        if damp is not None: m.dof_damping[6:] = np.maximum(m.dof_damping[6:], damp)
        if integ:                                   # move Kd into joint damping: implicit integration keeps the PD stable
            m.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
            m.dof_damping[W.va] += W.kd; W.kd = W.kd * 0
        if lockw: W.kp[12:15] = 1000
        W.reset(); w = 0.0; fell = None; acc = []
        for i in range(int(10 / dt)):
            W.substep((0.5, 0, 0))
            if i * dt > 2: acc.append(np.r_[W.d.sensor("lidar_gyro").data, W.d.sensor("lidar_acc").data, W.d.qpos[W.qa[12:15]]])
            if W.fallen: fell = i * dt; break
        a = np.array(acc) if acc else np.zeros((1, 9))
        print(f"{name:18s} dt={dt} armature>={arm} damping>={damp} {integ or 'euler'} stiffwaist={lockw}: fell={fell} dist={W.d.qpos[0]:.2f} m gyro RMS={np.sqrt((a[:,:3]**2).sum(1).mean()):.2f} acc p99={np.percentile(np.linalg.norm(a[:,3:6],axis=1),99):.1f} waist pk-pk deg={np.round(np.degrees(np.ptp(a[:,6:9],axis=0)),1)}")
print("---- why: link inertia about the joint vs kp/kd (explicit PD needs kd*dt/I < ~2)")
W = G1Walker(models["ros_29dof_rev_1_0"], pol); M = np.zeros((W.m.nv, W.m.nv)); mujoco.mj_fullM(W.m, W.d, M) if mujoco.mj_fullM.__doc__.count("dst") and False else None
