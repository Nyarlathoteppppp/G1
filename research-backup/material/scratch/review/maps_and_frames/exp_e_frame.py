"""E: which coordinates hold after the robot has been recognised in the stored office map AND in the map that was put aside in this run."""
import shutil, sys, os, warnings
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
work = Path(HERE) / "e"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
os.chdir(work)
cfg = g1.core_config()
m = feed(MapServer(cfg), packets); m.save("office"); office = m.frame
print("office frame", office)

D1, D2 = make(rot("z", 1.1), [3.0, -7.0, 0.0]), make(rot("z", -0.7), [5.0, 4.0, 0.0])
for first_turn in (0, 1):
    s = MapServer.load(cfg, "office")
    s._turn = first_turn
    events = []
    def feed_log(ps, now0, look=True):
        for k, p in enumerate(ps):
            s.on_packet(p)
            before = s.frame
            if look:
                s.background(now0 + k * 0.5)
            if s.frame != before:
                name = "office" if s.frame == office else "the map of the first minutes"
                events.append((round(p.t, 1), f"recognised in {name}; localised={s.joined}"))
    # The robot starts, drives a little and is not recognised yet (no search has succeeded), then the odometry starts anew.
    feed_log(shifted(packets[40:70], 2.0, D1, 100.0), 1000.0, look=False)
    r1 = s.frame
    feed_log(shifted(packets[50:], 3.0, D2, 200.0), 2000.0)
    if not s.joined:                             # drive the same way once more
        feed_log(shifted(packets[50:], 3.0, D2, 300.0), 3000.0)
    print(f"--- turn starts at {first_turn}: ", events)
    print("   localised:", s.joined, " frame is", "office" if s.frame == office else "NOT office (the map of the first minutes)" if s.frame == r1 else s.frame)
    if s.joined:
        # Where is the place that an operator calls (2.0, 0.5) in the office map? The odometry of session 3 is D2 * truth-ish frame of the first run.
        T_office_odom = inv(D2)                  # by construction
        goal = np.array([2.0, 0.5, 0.0])
        s.planner.go_to(goal[:2])
        real = transform(T_office_odom @ inv(s.backend.T_map_odom), goal[None])[0]
        print("   goto 2.0 0.5 leads to", np.round(real[:2], 2), "in office coordinates, i.e.", round(float(np.linalg.norm(real[:2] - goal[:2])), 2), "m away")
        s.save("office")
        t = MapServer.load(cfg, "office").stored[0]
        print("   after `save office`: frame kept?", t.frame == office)
