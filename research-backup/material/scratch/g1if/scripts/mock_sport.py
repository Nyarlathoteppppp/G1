"""Mock of the robot's "sport" RPC service, built only from the official unitree_sdk2py Server class. usage: mock_sport.py domain iface seconds [delay_ms]
Implements the *documented* interface; the watchdog (velocity expires after `duration`) is our assumption about the firmware."""
import sys, time, json, threading
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.rpc.server import Server
from unitree_sdk2py.g1.loco import g1_loco_api as A
dom, iface, sec = int(sys.argv[1]), sys.argv[2], float(sys.argv[3]); delay = float(sys.argv[4]) / 1000 if len(sys.argv) > 4 else 0
ChannelFactoryInitialize(dom, iface)
class Sport(Server):
    def __init__(self):
        super().__init__(A.LOCO_SERVICE_NAME); self.fsm = 1; self.v = (0, 0, 0); self.until = 0; self.log = []
    def Init(self):
        self._SetApiVersion(A.LOCO_API_VERSION)
        self._RegistHandler(A.ROBOT_API_ID_LOCO_GET_FSM_ID, self.get_fsm, False)
        self._RegistHandler(A.ROBOT_API_ID_LOCO_SET_FSM_ID, self.set_fsm, False)
        self._RegistHandler(A.ROBOT_API_ID_LOCO_SET_VELOCITY, self.set_vel, False)
    def get_fsm(self, p): return 0, json.dumps({"data": self.fsm})
    def set_fsm(self, p):
        i = json.loads(p)["data"]
        if i not in (0, 1, 2, 3, 4, 500, 501, 702, 706, 801): return 7302, ""
        self.fsm = i; return 0, ""
    def set_vel(self, p):
        time.sleep(delay)
        if self.fsm not in (500, 501, 801): return 7301, ""
        q = json.loads(p); self.v = tuple(q["velocity"]); self.until = time.monotonic() + q["duration"]; self.log.append((self.v, q["duration"])); return 0, ""
    def current(self): return self.v if time.monotonic() < self.until else (0, 0, 0)
s = Sport(); s.Init(); s.Start(False)
t0 = time.time(); last = None
while time.time() - t0 < sec:
    c = (s.fsm, s.current())
    if c != last: print(f"[mock {time.time()-t0:5.2f}s] fsm={c[0]} v={c[1]}", flush=True); last = c
    time.sleep(0.005)
print("velocity requests:", len(s.log), s.log[:2])
