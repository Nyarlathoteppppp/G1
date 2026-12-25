"""Headless G1 walker: official MJCF + official unitree_rl_gym policy. Simulation only."""
import math, time
import numpy as np, mujoco
from g1_policy_np import G1Policy

LEG_Q0 = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2)
LEG_KP = np.array([100, 100, 100, 150, 40, 40] * 2, float)
LEG_KD = np.array([2, 2, 2, 4, 2, 2] * 2, float)
UP_KP = np.array([300, 300, 300, 100, 100, 50, 50, 20, 20, 20, 100, 100, 50, 50, 20, 20, 20], float)   # deploy_real/configs/g1.yaml
UP_KD = np.array([3, 3, 3, 2, 2, 2, 2, 1, 1, 1, 2, 2, 2, 2, 1, 1, 1], float)
RPY_LIDAR, XYZ_LIDAR = (math.pi, 0.05112069379091391, 0), (0.0002835, 0.00003, 0.428434)               # torso_link -> mid360_link
RPY_CAM, XYZ_CAM = (0, 0.8307767239493009, 0), (0.0576235, 0.01753, 0.42987)
XYZ_TIMU = (-0.03959, -0.00224, 0.14792)


def quat_rpy(r, p, y):      # wxyz, R = Rz Ry Rx
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (r, p, y) for f in (math.cos, math.sin))
    return [cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy]


class G1Walker:
    def __init__(self, xml, policy, floor=False, dt=0.002, decim=10):
        s = mujoco.MjSpec.from_file(xml)
        names = [b.name for b in s.bodies]
        full = "torso_link" in names
        torso, off = (s.body("torso_link"), np.zeros(3)) if full else (s.body("pelvis"), np.array([-0.0039635, 0, 0.044]))
        for n, xyz, rpy in (("lidar", XYZ_LIDAR, RPY_LIDAR), ("camera", XYZ_CAM, RPY_CAM), ("torso_imu", XYZ_TIMU, (0, 0, 0))):
            torso.add_site(name=n, pos=list(np.array(xyz) + off), quat=quat_rpy(*rpy))
            for t, k in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"), (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "acc")):
                s.add_sensor(name=f"{n}_{k}", type=t, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=n)
        if floor:
            s.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
        s.option.timestep = dt
        self.m = m = s.compile(); self.d = mujoco.MjData(m)
        self.decim, self.dt = decim, dt
        self.nj = m.nu
        jid = [m.actuator_trnid[i, 0] for i in range(m.nu)]
        self.jnames = [m.joint(j).name for j in jid]
        self.qa, self.va = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
        self.q0 = np.r_[LEG_Q0, np.zeros(m.nu - 12)]
        self.kp = np.r_[LEG_KP, UP_KP[:m.nu - 12]]; self.kd = np.r_[LEG_KD, UP_KD[:m.nu - 12]]
        self.pi = G1Policy(policy); self.t_pi = self.t_mj = 0.0
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[self.qa] = self.q0
        self.act = np.zeros(12, np.float32); self.target = self.q0.copy(); self.n = 0; self.pi.reset()
        mujoco.mj_forward(self.m, self.d)

    def substep(self, cmd):
        """One physics step (dt); policy is evaluated every `decim` steps -> 50 Hz."""
        d = self.d
        d.ctrl[:] = (self.target - d.qpos[self.qa]) * self.kp - d.qvel[self.va] * self.kd
        t = time.perf_counter(); mujoco.mj_step(self.m, d); self.t_mj += time.perf_counter() - t
        self.n += 1
        if self.n % self.decim == 0:
            w, x, y, z = d.qpos[3:7]
            ph = 2 * math.pi * ((self.n * self.dt) % 0.8) / 0.8
            q, v = d.qpos[self.qa[:12]], d.qvel[self.va[:12]]
            obs = np.concatenate([d.qvel[3:6] * 0.25,                                                    # pelvis gyro, body frame
                                  [2*(w*y - z*x), -2*(z*y + w*x), 1 - 2*(w*w + z*z)],                   # gravity dir in body frame
                                  np.asarray(cmd) * [2.0, 2.0, 0.25], q - LEG_Q0, v * 0.05, self.act,
                                  [math.sin(ph), math.cos(ph)]]).astype(np.float32)
            t = time.perf_counter(); self.act = self.pi(obs); self.t_pi += time.perf_counter() - t
            self.target[:12] = self.act * 0.25 + LEG_Q0

    @property
    def yaw(self):
        w, x, y, z = self.d.qpos[3:7]
        return math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    @property
    def fallen(self):
        w, x, y, z = self.d.qpos[3:7]
        return self.d.qpos[2] < 0.5 or 1 - 2*(x*x + y*y) < 0.5
