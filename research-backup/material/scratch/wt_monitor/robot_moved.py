"""Simulated robot for real processes: its camera sits and stamps otherwise than in the drawing, and it walks a tour.
robot_moved.py PREFIX SECONDS DEG CM MS. Scratch only."""
import json, sys, threading, time
import numpy as np
from realtime.calibration.state import injection
from realtime.geometry import inv, transform
from realtime.runtime.links import ask
from realtime.simulation.live_robot import LiveRobot
TOUR = [(10.8, -2.4), (5.5, -2.1), (0.0, 0.0), (0.2, 2.4), (5.0, 2.9), (6.8, 0.6), (11.5, -2.4), (11.8, 0.0)]
prefix, duration, *e = sys.argv[1], float(sys.argv[2]), *map(float, sys.argv[3:6])
r = LiveRobot("office", seed=3, camera="forward", prefix=prefix)
r.camera.move(injection(*e))
r.world.goal = (11.3, 2.4, None)

class Stop(threading.Event):
    def set(self):
        if r.robot.t >= duration or r.robot.fallen: super().set()
r.stop = Stop()

def tour():
    goals, was = list(TOUR), None
    while not r.stop.wait(0.5) and goals:
        if r.final is None or r.T_true_map is None: continue
        try: s = ask("mapping", {"do": "status"}, 1.0, prefix)
        except OSError: continue
        if s["mode"] in ("arrived", "failed"):
            time.sleep(3.0)
            x, y = transform(inv(r.T_true_map), np.array([[*goals.pop(0), 0.0]]))[0, :2]
            ask("mapping", {"do": "goto", "x": float(x), "y": float(y)}, 1.0, prefix)
            time.sleep(2.0)
threading.Thread(target=tour, daemon=True).start()
try: print(json.dumps(r.run(duration)))
finally: r.close()
