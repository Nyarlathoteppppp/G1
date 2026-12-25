"""Finding 4: a robot that stands in a door has to turn. Real LocalMap, LocalNavigator and SafetySupervisor on simulated scans; the body does what the gate lets through.
For every pose: is there a yaw at which the planner wants to turn and the gate says no, so that nothing changes any more?"""
import sys
import time

import numpy as np

from realtime.config import g1
from realtime.geometry import inv, make, rot
from realtime.navigation.navigator import LocalNavigator, Mode
from realtime.runtime.front import FrontEnd
from realtime.runtime.messages import Goal, Guidance
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

width = float(sys.argv[1])
END = 0.7 * (6.0 - 1 + np.exp(-6.0))                               # where the synthetic walk ends: 9 s, 3 of them standing
w = World(name="door")
w.floor(-3, -3, 8, 3).wall(-3, -3, 8, -3).wall(-3, 3, 8, 3).wall(-3, -3, -3, 3).wall(8, -3, 8, 3)
w.wall(END, -3, END, -width / 2 - 0.06).wall(END, width / 2 + 0.06, END, 3)
data = walk(w, 9.0, speed=0.7, seed=5)
front, k = FrontEnd(g1.core_config(), session=1.0), 0
for scan in data.scans:
    j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
    front.on_imu(data.imu[k:j])
    k = j
    front.on_scan(scan)
s = front.snapshot
T_body, _, _ = front.body_pose(s.t)
print(f"door {width:.2f} m, robot at x = {T_body[0, 3]:.2f}, y = {T_body[1, 3]:.2f}; the door is at x = {END:.2f} in the world")
start, stuck, n = time.time(), [], 0
for dx in (-0.10, 0.0, 0.10):
    for dy in (-0.05, 0.0, 0.05):
        for want in (1.5, -1.5, 3.0):
            nav, gate = LocalNavigator(g1.core_config().navigator), SafetySupervisor(g1.core_config().safety)
            gate._healthy_since, x, y, yaw, t = -10.0, T_body[0, 3] + dx, T_body[1, 3] + dy, 0.0, s.t
            gate.arm(t)
            goal, out, still, blocked, released = Goal(1, np.array([x, y]), want), None, 0.0, 0, np.zeros(3)
            while t < s.t + 60.0:
                t += 0.1
                T = make(rot("z", yaw), [x, y, T_body[2, 3]])
                nav.accept(Guidance(t, np.eye(4), goal, np.array([[x, y], [x, y]])))
                out = nav.step(t, s.local, T, np.array([released[0], released[1], released[2]]), 0.1, None, released)
                g = gate.step(SafetyInput(t, 0.05, 0.005, out.command, 0.01, points_body=front._points_now(s, T), points_age=0.05, velocity=released))
                released = g.command
                blocked += "turn_blocked" in g.reasons
                x, y, yaw = x + 0.1 * (np.cos(yaw) * released[0] - np.sin(yaw) * released[1]), y + 0.1 * (np.sin(yaw) * released[0] + np.cos(yaw) * released[1]), yaw + 0.1 * released[2]
                still = still + 0.1 if np.abs(released).max() < 1e-3 else 0.0
                if nav.mode in (Mode.ARRIVED, Mode.FAILED):
                    break
            n += 1
            if nav.mode not in (Mode.ARRIVED, Mode.FAILED):
                stuck.append((dx, dy, want, round(yaw, 2), round(still, 1), nav.mode.value, out.note, np.round(out.command, 2).tolist(), g.reasons))
print(f"   {n} cases of 60 s with a body that follows the gate exactly: {len(stuck)} neither arrived nor failed ({time.time() - start:.0f} s wall)")
for q in stuck:
    print("     ", dict(zip(("dx", "dy", "wanted yaw", "yaw", "standing still for", "mode", "note", "planner", "gate"), q)))
