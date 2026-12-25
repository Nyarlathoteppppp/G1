"""E again, with real second and third sessions (their own odometry runs), decisions made by the program itself."""
import shutil, sys, os, warnings
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
r1, truth1 = cached("room_r1", lambda: packets_of(walk(room(), 10.0, speed=0.7, start=(1.0, 0.3), seed=5), 2.0))
r2, truth2 = cached("room_r2", lambda: packets_of(walk(room(), 15.0, speed=0.7, start=(4.5, 0.3), seed=7), 3.0))
work = Path(HERE) / "e"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
def later(ps, session, dt):
    out = []
    for p in ps:
        q = ScanPacket.read(p.buffer()); q.t, q.session, q.trajectory = p.t + dt, session, p.trajectory.copy()
        q.trajectory[:, 0] += dt; out.append(q)
    return out
def true_map_odom(ps, tr):                        # odometry frame -> world, from the last pose
    p = ps[-1]; return tr[round(p.t, 3)] @ inv(p.T_odom_imu)

m = feed(MapServer(cfg), packets); m.save("office"); office = m.frame
W_O = true_map_odom(packets, truth) @ inv(m.backend.T_map_odom)          # office map -> world
W_2 = true_map_odom(r2, truth2)
for first_turn in (0, 1):
    s = MapServer.load(cfg, "office"); s._turn = first_turn
    for p in later(r1, 2.0, 100.0): s.on_packet(p)          # the first seconds: not recognised yet
    young, n1 = s.frame, len(s.backend.keyframes)
    log, before = [], None
    for k, p in enumerate(later(r2, 3.0, 200.0)):           # the odometry has started anew
        s.on_packet(p)
        before = s.frame
        s.background(2000.0 + 0.1 * k)
        if s.frame != before:
            log.append((round(p.t - 200, 1), "recognised in the " + ("OFFICE map" if s.frame == office else "map of the first seconds"), f"localised={s.joined}"))
    print(f"--- order {first_turn}: keyframes office {len(m.backend.keyframes)}, first seconds {n1};", log)
    if s.joined:
        goal = np.array([2.0, 0.5, 0.0])                    # a place the operator knows in office coordinates
        want = transform(W_O, goal[None])[0, :2]
        got = transform(W_2 @ inv(s.backend.T_map_odom), goal[None])[0, :2]
        print("    `goto 2.0 0.5` means the place", np.round(want, 2), "of the building; the robot goes to", np.round(got, 2), f"-> {np.linalg.norm(got - want):.2f} m off")
    s.save("again")
