"""Finding 4, wider scan: random poses at a door, body = exactly what the gate lets through (no drift), optional sideways creep like the simulated robot."""
import sys
import time
from collections import Counter

import numpy as np

from realtime.config import g1
from realtime.geometry import make, rot
from realtime.navigation.navigator import LocalNavigator, Mode
from realtime.runtime.front import FrontEnd
from realtime.runtime.messages import Goal, Guidance
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

width, N, seed = float(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
LIMIT = float(sys.argv[4]) if len(sys.argv) > 4 else 25.0
END = 0.7 * (6.0 - 1 + np.exp(-6.0))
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
rng = np.random.default_rng(seed)
door = np.array([END - (data.truth[-1][0, 3] - np.asarray(s.lio.T_world_imu)[0, 3]), -(data.truth[-1][1, 3] - np.asarray(s.lio.T_world_imu)[1, 3])])
start, count, rows = time.time(), Counter(), []
for i in range(N):
    if time.time() - start > 200:
        break
    nav, gate = LocalNavigator(g1.core_config().navigator), SafetySupervisor(g1.core_config().safety)
    x, y, yaw, t = door[0] + rng.uniform(-0.45, 0.45), door[1] + rng.uniform(-0.12, 0.12), rng.uniform(-0.6, 0.6) + (np.pi if rng.random() < 0.5 else 0), s.t
    want = yaw + rng.choice([-1, 1]) * rng.uniform(0.6, 3.0)
    gate._healthy_since = -10.0
    gate.arm(t)
    goal, released, first, blocked = Goal(1, np.array([x, y]), float(want)), np.zeros(3), (round(x - door[0], 2), round(y - door[1], 2), round(yaw, 2), round(float(want), 2)), 0
    same = 0.0
    while t < s.t + 90.0 + LIMIT and same < LIMIT:
        t += 0.1
        T = make(rot("z", yaw), [x, y, T_body[2, 3]])
        nav.accept(Guidance(t, np.eye(4), goal, np.array([[x, y], [goal.position[0], goal.position[1]]])))
        out = nav.step(t, s.local, T, released, 0.1, None, released)
        g = gate.step(SafetyInput(t, 0.05, 0.005, out.command, 0.01, points_body=front._points_now(s, T), points_age=0.05, velocity=released))
        released = g.command
        blocked += "turn_blocked" in g.reasons
        dx, dy, dw = released * 0.1
        x, y, yaw = x + np.cos(yaw) * dx - np.sin(yaw) * dy, y + np.sin(yaw) * dx + np.cos(yaw) * dy, yaw + dw
        same = same + 0.1 if np.abs(released).max() < 1e-3 and np.any(out.command) else 0.0
        if nav.mode in (Mode.ARRIVED, Mode.FAILED):
            break
    end = nav.mode.value if nav.mode in (Mode.ARRIVED, Mode.FAILED) else "stands still for ever" if same >= LIMIT - 0.2 else "still going after 90 s"
    count[end] += 1
    if end not in ("arrived", "failed"):
        rows.append((first, end, round(yaw, 2), nav.mode.value, out.note, np.round(out.command, 2).tolist(), g.reasons, blocked))
print(f"door {width} m: {dict(count)}, {time.time() - start:.0f} s wall")
for r in rows[:10]:
    print("    pose at the door, yaw, wanted:", r[0], "->", *r[1:])
