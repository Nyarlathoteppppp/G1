"""usage: dds_pub.py iface domain hz seconds   (synthetic LowState, tick = low 32 bits of monotonic us)"""
import sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
iface, dom, hz, sec = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
ChannelFactoryInitialize(dom, iface)
p = ChannelPublisher("rt/lowstate", LowState_); p.Init(); m = unitree_hg_msg_dds__LowState_()
time.sleep(1.5); n = int(hz * sec); t = time.monotonic(); bad = 0
for i in range(n):
    m.mode_machine = 5; m.version[0] = i % 60000; m.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
    m.tick = (time.monotonic_ns() // 1000) & 0xFFFFFFFF
    bad += not p.Write(m)
    t += 1 / hz; time.sleep(max(0, t - time.monotonic()))
print(f"pub: sent {n}, write failures {bad}"); time.sleep(0.5)
