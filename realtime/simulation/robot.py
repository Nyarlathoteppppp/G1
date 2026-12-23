"""Walking G1 in MuJoCo: official model, public walking policy, velocity interface. Simulation only.

The controller of the real robot is not public. Step response, sway and minimum speed of this model are
a stand-in and have to be measured on the hardware before any number is transferred.
"""
from __future__ import annotations

import os
from collections import deque
from pathlib import Path

import numpy as np

from realtime.config import g1
from realtime.geometry import matrix_to_quat

from .policy import WalkingPolicy
from .world import World

RL_GYM = Path(os.environ.get("G1_RL_GYM", Path(__file__).resolve().parents[1] / "third_party/unitree_rl_gym"))   # run.sh sim-assets
_Q0 = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2)
_KP = np.array([100, 100, 100, 150, 40, 40] * 2, float)
_KD = np.array([2, 2, 2, 4, 2, 2] * 2, float)
STEP_PERIOD = 0.8


class G1Robot:
    """12 leg joints, upper body fixed. `step()` advances one physics step of 2.5 ms."""

    dt = 0.0025
    decimation = 8

    def __init__(self, world: World, root: Path = RL_GYM):
        import mujoco

        self._mj = mujoco
        spec = mujoco.MjSpec.from_file(str(root / "resources/robots/g1_description/g1_12dof.xml"))
        world.add_to_spec(spec)
        pelvis = spec.body("pelvis")
        T = g1.T_BODY_IMU
        q = matrix_to_quat(T[:3, :3])
        pelvis.add_site(name="lidar_imu", pos=T[:3, 3].tolist(), quat=[q[3], q[0], q[1], q[2]])
        for kind, name in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"), (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "accel")):
            spec.add_sensor(name=name, type=kind, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="lidar_imu")
        spec.option.timestep = self.dt
        self.model = m = spec.compile()
        self.data = mujoco.MjData(m)
        self.world = world
        j = [m.actuator_trnid[i, 0] for i in range(m.nu)]
        self._qa, self._va = m.jnt_qposadr[j], m.jnt_dofadr[j]
        self._policy = WalkingPolicy(root / "deploy/pre_train/g1/motion.pt")
        self._site = m.site("lidar_imu").id
        self._mocap = [m.body(f"walker_{k}").mocapid[0] for k in range(len(world.walkers))]
        names = [m.geom(i).name for i in range(m.ngeom)]
        self._item = np.array([int(n[5:]) if n.startswith("item_") else -1 for n in names])
        self._walker = np.array([int(n[12:]) if n.startswith("walker_geom_") else -1 for n in names])
        self._foot = np.array([m.body(m.geom_bodyid[i]).name.endswith("ankle_roll_link") for i in range(m.ngeom)])
        self.reset(world.start)

    def reset(self, start=(0.0, 0.0, 0.0)) -> None:
        d = self.data
        self._mj.mj_resetData(self.model, d)
        x, y, yaw = start
        d.qpos[:3] = [x, y, 0.793]
        d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        d.qpos[self._qa] = _Q0
        self._action = np.zeros(12, np.float32)
        self._target = _Q0.copy()
        self._n = 0
        self._policy.reset()
        self.command = np.zeros(3)
        self._still = (0.0, None)
        self.contacts: list[dict] = []
        self._past = deque(maxlen=int(0.5 / (self.dt * self.decimation)) + 1)    # positions of the last half second
        self._mj.mj_forward(self.model, d)

    @property
    def t(self) -> float:
        return self._n * self.dt

    def step(self) -> None:
        d, m = self.data, self.model
        for k, w in zip(self._mocap, self.world.walkers):
            w.advance(self.dt, self.t, d.qpos[:2])
            d.mocap_pos[k, :2] = w.position()
        d.ctrl[:] = (self._target - d.qpos[self._qa]) * _KP - d.qvel[self._va] * _KD
        self._mj.mj_step(m, d)
        self._n += 1
        if d.ncon:
            g = d.contact.geom
            for c, (a, b) in enumerate(g if len(g) < 40 else g[:40]):
                i = self._item[a] if self._item[a] >= 0 else self._item[b]
                w = self._walker[a] if self._walker[a] >= 0 else self._walker[b]
                if w >= 0:
                    self._hit(f"walker_{w}", self.world.walkers[w].position())
                elif i >= 0:
                    o = self.world.items[i]
                    if o.label != "floor" and o.label != "pit":
                        self._hit(o.label or f"item_{i}", d.contact.pos[c])
        if self._n % self.decimation == 0:
            self._past.append(d.qpos[:2].copy())
            w, x, y, z = d.qpos[3:7]
            phase = 2 * np.pi * (self.t % STEP_PERIOD) / STEP_PERIOD
            obs = np.concatenate([d.qvel[3:6] * 0.25, [2 * (w * y - z * x), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)],
                                  self._reference() * [2.0, 2.0, 0.25], d.qpos[self._qa] - _Q0, d.qvel[self._va] * 0.05, self._action,
                                  [np.sin(phase), np.cos(phase)]]).astype(np.float32)
            self._action = self._policy(obs)
            self._target = self._action * 0.25 + _Q0

    def _reference(self) -> np.ndarray:
        """Velocity given to the policy. Told to stand, the public policy keeps stepping and wanders off by metres. The
        stock controller is expected to stand still, so a slow position loop takes its place here."""
        if self.command.any():
            self._still = (self.t, None)
            return self.command
        since, hold = self._still
        if self.t - since < 0.6:                     # let the walk come to rest first
            return self.command
        p = self.pose()
        if hold is None:
            self._still = since, p
            return self.command
        e = hold - p
        c, s = np.cos(p[2]), np.sin(p[2])
        turn = np.arctan2(np.sin(e[2]), np.cos(e[2]))
        return np.clip([1.5 * (c * e[0] + s * e[1]), 1.5 * (-s * e[0] + c * e[1]), 1.5 * turn], [-0.3, -0.3, -0.4], [0.3, 0.3, 0.4])

    def _hit(self, what: str, where: np.ndarray) -> None:
        """`approach` is how fast the robot itself moved towards the thing during the last half second. It tells whether
        the robot walked into somebody or somebody into the robot."""
        if self.contacts and self.contacts[-1]["what"] == what and self.t - self.contacts[-1]["until"] < 0.5:
            self.contacts[-1]["until"] = round(self.t, 3)
            return
        p, old = self.data.qpos[:2], self._past[0] if self._past else self.data.qpos[:2]
        d = where[:2] - p
        v = (p - old) / max(len(self._past) * self.dt * self.decimation, 0.02)
        self.contacts.append({"t": round(self.t, 3), "until": round(self.t, 3), "what": what, "approach": round(float(v @ d / max(np.linalg.norm(d), 1e-6)), 2),
                              "speed": round(float(np.linalg.norm(v)), 2)})

    @property
    def collisions(self) -> list[tuple[float, str]]:
        return [(c["t"], c["what"]) for c in self.contacts]

    # ---- ground truth -------------------------------------------------------------------------
    def imu_pose(self) -> tuple[np.ndarray, np.ndarray]:
        return self.data.site_xmat[self._site].reshape(3, 3).copy(), self.data.site_xpos[self._site].copy()

    def imu_reading(self) -> np.ndarray:
        return self.data.sensordata[:6].copy()

    def leg_angles(self) -> np.ndarray:
        """Left leg, then right leg: hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll."""
        return self.data.qpos[self._qa].copy()

    def pose(self) -> np.ndarray:
        w, x, y, z = self.data.qpos[3:7]
        return np.array([self.data.qpos[0], self.data.qpos[1], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])

    def velocity(self) -> np.ndarray:
        """Planar body velocity and yaw rate."""
        yaw = self.pose()[2]
        v = self.data.qvel[:2]
        return np.array([np.cos(yaw) * v[0] + np.sin(yaw) * v[1], -np.sin(yaw) * v[0] + np.cos(yaw) * v[1], self.data.qvel[5]])

    @property
    def fallen(self) -> bool:
        w, x, y, z = self.data.qpos[3:7]
        return bool(self.data.qpos[2] < 0.45 or 1 - 2 * (x * x + y * y) < 0.5)
