import math
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import IMUState_

ChannelFactoryInitialize(0, "eth0")
ss = []
for k in [
    "odom_torso",
    "odom_pelvis",
    "fusion_odom",
    "fusion_odom_torso",
    "secondary_imu",
    "odommodestate",
]:
    t = {"secondary_imu": IMUState_, "odommodestate": SportModeState_}.get(k, Odometry_)
    s = ChannelSubscriber(("rt/state_estimator/" if t == Odometry_ else "rt/") + k, t)
    a = []

    def cb(m, a=a, t=t):
        if t == Odometry_:
            p = m.pose.pose.position
            v = [p.x, p.y, p.z]
        elif t == IMUState_:
            v = list(m.accelerometer) + list(m.gyroscope)
        else:
            v = list(m.position)
        a.append([time.monotonic()] + v)

    s.Init(cb, 30)
    ss.append((s, k, a))
time.sleep(5)
for s, k, a in ss:
    s.Close()
    if len(a) > 1:
        print(
            k,
            len(a),
            round((len(a) - 1) / (a[-1][0] - a[0][0]), 1),
            a[0][1:],
            max(math.dist(v[1:4], a[0][1:4]) for v in a),
        )
    else:
        print(k, len(a))
