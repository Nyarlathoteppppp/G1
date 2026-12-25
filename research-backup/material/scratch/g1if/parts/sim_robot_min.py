"""Simulated G1 behind the real Unitree DDS interfaces (official Server class). usage: sim_robot.py <domain != 0> <iface> <seconds> <unitree_rl_gym dir>
deps: numpy, mujoco, unitree_sdk2py, cyclonedds 0.10.x (never 11.x).  ASSUMPTION: velocity drops to zero when `duration` expires."""
import json, math, os, sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.rpc.server import Server
from unitree_sdk2py.g1.loco import g1_loco_api as A
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_ as new_lowstate
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import Header_
from unitree_sdk2py.idl.builtin_interfaces.msg.dds_ import Time_
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseWithCovariance_, TwistWithCovariance_, Pose_, Twist_, Point_, Quaternion_, Vector3_
import mujoco
from g1_walker_min import G1Walker                       # appendix A

class Sport(Server):
    def __init__(self): super().__init__(A.LOCO_SERVICE_NAME); self.fsm = 500; self.v = (0., 0., 0.); self.until = 0.
    def Init(self):
        self._SetApiVersion(A.LOCO_API_VERSION)
        for api, fn in ((A.ROBOT_API_ID_LOCO_GET_FSM_ID, self.get), (A.ROBOT_API_ID_LOCO_SET_FSM_ID, self.set), (A.ROBOT_API_ID_LOCO_SET_VELOCITY, self.vel)): self._RegistHandler(api, fn, False)
    def get(self, p): return 0, json.dumps({"data": self.fsm})
    def set(self, p): self.fsm = json.loads(p)["data"]; return 0, ""
    def vel(self, p):
        if self.fsm not in (500, 501): return 7301, ""   # to test the "accepted but not executed" trap, return 0 here instead
        q = json.loads(p); self.v = tuple(q["velocity"]); self.until = time.monotonic() + q["duration"]; return 0, ""
    def cmd(self): return self.v if time.monotonic() < self.until else (0., 0., 0.)

dom, iface, sec, gym = int(sys.argv[1]), sys.argv[2], float(sys.argv[3]), sys.argv[4]; assert dom != 0, "domain 0 is the real robot"
ChannelFactoryInitialize(dom, iface); s = Sport(); s.Init(); s.Start(False)
pub_ls, pub_od = ChannelPublisher("rt/lf/lowstate", LowState_), ChannelPublisher("rt/state_estimator/odom_pelvis", Odometry_); pub_ls.Init(); pub_od.Init()
w = G1Walker(gym + "/resources/robots/g1_description/scene.xml", gym + "/deploy/pre_train/g1/motion.pt"); ls = new_lowstate(); ls.mode_machine = 5
t0, k = time.monotonic(), 0
while k * .02 < sec:
    c = s.cmd(); [w.substep(c) for _ in range(10)]; k += 1; d = w.d; f = lambda a: [float(x) for x in a]      # 20 ms of physics
    ls.tick = round(d.time * 1000); ls.imu_state.quaternion = f(d.qpos[3:7]); ls.imu_state.gyroscope = f(d.qvel[3:6])      # wxyz, body rates
    for i in range(12): ls.motor_state[i].q, ls.motor_state[i].dq = float(d.qpos[7 + i]), float(d.qvel[6 + i])
    pub_ls.Write(ls)
    W, X, Y, Z = f(d.qpos[3:7]); R = d.body("pelvis").xmat.reshape(3, 3); now = time.time()
    pub_od.Write(Odometry_(Header_(Time_(int(now), int(now % 1 * 1e9)), "odom"), "pelvis", PoseWithCovariance_(Pose_(Point_(*f(d.qpos[:3])), Quaternion_(X, Y, Z, W)), [0.] * 36),
                           TwistWithCovariance_(Twist_(Vector3_(*f(R.T @ d.qvel[:3])), Vector3_(*f(d.qvel[3:6]))), [0.] * 36)))
    time.sleep(max(0., t0 + k * .02 - time.monotonic()))
print(f"[sim] final x={d.qpos[0]:.3f} y={d.qpos[1]:.3f} z={d.qpos[2]:.3f}", flush=True); os._exit(0)
