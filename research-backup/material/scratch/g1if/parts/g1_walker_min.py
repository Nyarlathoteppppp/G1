"""Headless G1 walker: official unitree_rl_gym policy + MJCF, no torch. Simulation only. deps: numpy, mujoco"""
import io, math, pickle, zipfile
import numpy as np, mujoco

class _Obj:                                              # inert container: nothing from the pickle is executed
    def __init__(self, *a): self.state = {}
    def __setstate__(self, s): self.state = s
class _Unpickler(pickle.Unpickler):
    def __init__(self, f, blobs): super().__init__(f); self.blobs = blobs
    def persistent_load(self, pid): return self.blobs[pid[2]]
    def find_class(self, module, name):
        if name == "_rebuild_tensor_v2": return lambda st, off, size, stride, *_: st[off:off + int(np.prod(size))].reshape(size)
        if name == "_rebuild_parameter": return lambda d, *_: d
        if module == "torch" and name.endswith("Storage"): return name
        return dict if name == "OrderedDict" else _Obj

def load_weights(path):
    z = zipfile.ZipFile(path); root = z.namelist()[0].split("/")[0]; out = {}
    blobs = {n.rsplit("/", 1)[1]: np.frombuffer(z.read(n), "<f4") for n in z.namelist() if n.startswith(root + "/data/")}
    def walk(o, prefix):
        for k, v in (o.state.items() if isinstance(o, _Obj) else ()):
            if isinstance(v, np.ndarray): out[prefix + k] = np.array(v, np.float32)
            elif isinstance(v, _Obj): walk(v, prefix + k + ".")
    walk(_Unpickler(io.BytesIO(z.read(root + "/data.pkl")), blobs).load(), ""); return out

class G1Policy:                                          # LSTM(47->64) -> Linear(32) -> ELU -> Linear(12)
    def __init__(self, path):
        w = self.w = load_weights(path); self.b = w["memory.bias_ih_l0"] + w["memory.bias_hh_l0"]; self.reset()
    def reset(self): self.h = np.zeros(64, np.float32); self.c = np.zeros(64, np.float32)
    def __call__(self, x):
        w = self.w; g = w["memory.weight_ih_l0"] @ x + w["memory.weight_hh_l0"] @ self.h + self.b
        i, f, o = (1 / (1 + np.exp(-g[s:s + 64])) for s in (0, 64, 192))
        self.c = f * self.c + i * np.tanh(g[128:192]); self.h = o * np.tanh(self.c)
        y = w["actor.0.weight"] @ self.h + w["actor.0.bias"]; y = np.where(y > 0, y, np.expm1(np.minimum(y, 0)))
        return w["actor.2.weight"] @ y + w["actor.2.bias"]

class G1Walker:
    Q0 = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2); KP = np.array([100, 100, 100, 150, 40, 40] * 2, float); KD = np.array([2, 2, 2, 4, 2, 2] * 2, float)
    # pelvis -> sensor in the 12-DoF model (torso welded to pelvis, waist offset (-0.0039635, 0, 0.044)); quaternions wxyz
    SITES = {"lidar": ((-0.0036800, 0.00003, 0.472434), (0.0, 0.999673, 0.0, -0.025558)), "camera": ((0.05366, 0.01753, 0.47387), (0.914960, 0.0, 0.403545, 0.0))}
    def __init__(self, scene_xml, motion_pt):
        s = mujoco.MjSpec.from_file(scene_xml)
        for n, (p, q) in self.SITES.items():
            s.body("pelvis").add_site(name=n, pos=p, quat=q)
            for t, k in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"), (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "acc")): s.add_sensor(name=f"{n}_{k}", type=t, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=n)
        s.option.timestep = 0.002; self.m = s.compile(); self.d = mujoco.MjData(self.m); self.pi = G1Policy(motion_pt); self.reset()
    def reset(self):
        mujoco.mj_resetData(self.m, self.d); self.d.qpos[7:19] = self.Q0; self.act = np.zeros(12, np.float32); self.target = self.Q0.copy(); self.n = 0; self.pi.reset(); mujoco.mj_forward(self.m, self.d)
    def substep(self, cmd):                              # 2 ms physics; policy every 10th step (50 Hz). cmd = (vx, vy, wz) m/s, rad/s
        d = self.d; q, v = d.qpos[7:19], d.qvel[6:18]
        d.ctrl[:12] = (self.target - q) * self.KP - v * self.KD; mujoco.mj_step(self.m, d); self.n += 1
        if self.n % 10: return
        w, x, y, z = d.qpos[3:7]; ph = 2 * math.pi * (self.n * 0.002 % 0.8) / 0.8
        obs = np.concatenate([d.qvel[3:6] * 0.25, [2*(w*y - z*x), -2*(z*y + w*x), 1 - 2*(w*w + z*z)], np.multiply(cmd, [2.0, 2.0, 0.25]),
                              q - self.Q0, v * 0.05, self.act, [math.sin(ph), math.cos(ph)]]).astype(np.float32)
        self.act = self.pi(obs); self.target = self.act * 0.25 + self.Q0
