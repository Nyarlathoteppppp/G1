"""Simulated G1 behind the REAL Unitree interfaces: official RPC Server class ("sport"), hg LowState_, nav_msgs Odometry_.
12-DoF demo policy in MuJoCo, real time.  usage: sim_robot.py domain iface seconds.   NEVER run on domain 0 with a robot attached.
Assumption (not verified on hardware): velocity drops to zero when `duration` expires."""
import sys, time, json, threading, math
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/g1if/scripts")
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.rpc.server import Server
from unitree_sdk2py.g1.loco import g1_loco_api as A
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_ as new_lowstate
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import Header_
from unitree_sdk2py.idl.builtin_interfaces.msg.dds_ import Time_
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseWithCovariance_, TwistWithCovariance_, Pose_, Twist_, Point_, Quaternion_, Vector3_
from g1_sim import G1Walker
dom, iface, sec = int(sys.argv[1]), sys.argv[2], float(sys.argv[3]); assert dom != 0, "refusing domain 0"
R = "/home/user/ref/unitreerobotics/unitree_rl_gym/"
class Sport(Server):
    def __init__(self): super().__init__(A.LOCO_SERVICE_NAME); self.fsm = 500; self.v = (0., 0., 0.); self.until = 0.; self.n = 0
    def Init(self):
        self._SetApiVersion(A.LOCO_API_VERSION)
        for api, fn in ((A.ROBOT_API_ID_LOCO_GET_FSM_ID, self.get), (A.ROBOT_API_ID_LOCO_SET_FSM_ID, self.setf), (A.ROBOT_API_ID_LOCO_SET_VELOCITY, self.vel)): self._RegistHandler(api, fn, False)
    def get(self, p): return 0, json.dumps({"data": self.fsm})
    def setf(self, p): self.fsm = json.loads(p)["data"]; return 0, ""
    def vel(self, p):
        if self.fsm not in (500, 501): return 7301, ""
        q = json.loads(p); self.v = tuple(q["velocity"]); self.until = time.monotonic() + q["duration"]; self.n += 1; return 0, ""
    def cmd(self): return self.v if time.monotonic() < self.until else (0., 0., 0.)
ChannelFactoryInitialize(dom, iface); s = Sport(); s.Init(); s.Start(False)
ps, po = ChannelPublisher("rt/lf/lowstate", LowState_), ChannelPublisher("rt/state_estimator/odom_pelvis", Odometry_); ps.Init(); po.Init()
w = G1Walker(R + "resources/robots/g1_description/scene.xml", R + "deploy/pre_train/g1/motion.pt"); ls = new_lowstate(); ls.mode_machine = 5
t0 = time.monotonic(); late = 0.; k = 0
while k * .02 < sec:
    c = s.cmd()
    for _ in range(10): w.substep(c)                                            # 10 x 2 ms = 20 ms of physics
    k += 1; d = w.d; q = d.qpos[3:7]
    ls.tick = int(round(d.time * 1000)); ls.imu_state.quaternion = [float(x) for x in q]; ls.imu_state.gyroscope = [float(x) for x in d.qvel[3:6]]     # wxyz
    for i in range(12): ls.motor_state[i].q = float(d.qpos[7 + i]); ls.motor_state[i].dq = float(d.qvel[6 + i])
    ps.Write(ls)
    now = time.time(); p = d.qpos[:3]; W, X, Y, Z = q
    Rm = np.array([[1-2*(Y*Y+Z*Z), 2*(X*Y-W*Z), 2*(X*Z+W*Y)], [2*(X*Y+W*Z), 1-2*(X*X+Z*Z), 2*(Y*Z-W*X)], [2*(X*Z-W*Y), 2*(Y*Z+W*X), 1-2*(X*X+Y*Y)]]); vb = Rm.T @ d.qvel[:3]
    po.Write(Odometry_(Header_(Time_(int(now), int(now % 1 * 1e9)), "odom"), "pelvis", PoseWithCovariance_(Pose_(Point_(*map(float, p)), Quaternion_(float(X), float(Y), float(Z), float(W))), [0.] * 36),
                       TwistWithCovariance_(Twist_(Vector3_(*map(float, vb)), Vector3_(*map(float, d.qvel[3:6]))), [0.] * 36)))
    slack = t0 + k * .02 - time.monotonic(); late = max(late, -slack)
    if slack > 0: time.sleep(slack)
print(f"[sim] {k*.02:.0f} s, velocity requests {s.n}, worst loop lateness {late*1000:.1f} ms, final x={w.d.qpos[0]:.3f} y={w.d.qpos[1]:.3f} yaw={w.yaw:.3f}, fallen={w.fallen}", flush=True)
import os; os._exit(0)
