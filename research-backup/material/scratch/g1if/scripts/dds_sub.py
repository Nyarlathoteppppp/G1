"""usage: dds_sub.py iface domain seconds"""
import sys, time, resource
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
import cyclonedds, importlib.metadata as im
iface, dom, sec = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
ChannelFactoryInitialize(dom, iface); L = []; seq = []
def cb(m): L.append(((time.monotonic_ns() // 1000) & 0xFFFFFFFF) - m.tick); seq.append(m.version[0])
s = ChannelSubscriber("rt/lowstate", LowState_); s.Init(cb, 10); time.sleep(sec)
L2 = sorted(L); q = lambda p: L2[min(len(L2) - 1, int(p * len(L2)))]
gaps = sum(b - a - 1 for a, b in zip(seq, seq[1:]) if b > a)
r = resource.getrusage(resource.RUSAGE_SELF)
print(f"sub py{sys.version.split()[0]} cyclonedds {im.version('cyclonedds')}: received {len(L)}, seq gaps {gaps}, latency us p50/p95/p99/max = {q(.5)}/{q(.95)}/{q(.99)}/{L2[-1]}, cpu {(r.ru_utime+r.ru_stime)/sec*100:.0f}%" if L else "sub: NOTHING RECEIVED")
