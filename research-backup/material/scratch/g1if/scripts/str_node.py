"""usage: str_node.py pub|sub topic seconds  -- simple std_msgs String_ endpoint"""
import sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
role, topic, sec = sys.argv[1], sys.argv[2], float(sys.argv[3]); ChannelFactoryInitialize(1, "lo"); n = 0
if role == "pub":
    p = ChannelPublisher(topic, String_); p.Init(); t = time.time()
    while time.time() - t < sec: p.Write(String_(data="x")); n += 1; time.sleep(0.02)
else:
    def cb(m):
        global n; n += 1
    s = ChannelSubscriber(topic, String_); s.Init(cb, 10); time.sleep(sec)
print(role, "count", n)
