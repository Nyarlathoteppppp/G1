"""Official LocoClient against sim_robot.py: walk 4 s re-sending at 10 Hz, then go SILENT (simulated crash); measure how far the robot still travels."""
import sys, time, math
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
dom, iface = int(sys.argv[1]), sys.argv[2]; dur = float(sys.argv[3]); cont = len(sys.argv) > 4; assert dom != 0
ChannelFactoryInitialize(dom, iface); O, L = [], []
so = ChannelSubscriber("rt/state_estimator/odom_pelvis", Odometry_); so.Init(lambda m: O.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)), 10)
sl = ChannelSubscriber("rt/lf/lowstate", LowState_); sl.Init(lambda m: L.append((m.tick, m.mode_machine)), 10)
c = LocoClient(); c.SetTimeout(0.3); c.Init(); time.sleep(1.5); print("GetFsmId ->", c.GetFsmId(), " first lowstate:", L[-1] if L else None, " odom msgs:", len(O))
codes, rtt = [], []; t0 = time.monotonic()
while time.monotonic() - t0 < 4.0:
    a = time.monotonic(); codes.append(c.SetVelocity(.5, 0, 0, 864000. if cont else dur)); rtt.append(time.monotonic() - a); time.sleep(max(0, .1 - rtt[-1]))
ts = time.monotonic(); x0 = O[-1]; time.sleep(4.0); x1 = O[-1]
vs = [o[3] for o in O if ts - 2 < o[0] < ts]; moving = [o[0] - ts for o in O if o[0] > ts and abs(o[3]) > .15]
rtt.sort(); print(f"duration={'continous_move (864000 s)' if cont else dur}: codes {sorted(set(codes))} x{len(codes)}, RTT p50 {rtt[len(rtt)//2]*1000:.1f} max {rtt[-1]*1000:.1f} ms; steady speed {sum(vs)/len(vs):.3f} m/s; after client went silent the robot moved {math.hypot(x1[1]-x0[1], x1[2]-x0[2]):.3f} m in 4 s, last |vx|>0.15 at +{max(moving) if moving else 0:.2f} s")
import os; sys.stdout.flush(); os._exit(0)
