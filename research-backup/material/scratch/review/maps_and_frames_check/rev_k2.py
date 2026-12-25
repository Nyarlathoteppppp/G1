"""K2: the stored map covers a piece of a corridor; the robot starts in another piece of the same corridor (doors every 5 m, all closed)."""
import sys, os, shutil
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
def corridor(length=90.0, width=2.4, door=0.9, recess=0.10, step=5.0):
    w = World(name="corridor")
    w.floor(-2, -4, length + 2, 4)
    h = width / 2
    for side in (-1, 1):
        y, z = side * h, side * (h + recess)
        x = 0.0
        while x < length:
            a = x + 2.0 + (0.8 if side > 0 else 0.0)
            w.wall(x, y, a, y).wall(a, y, a, z).wall(a, z, a + door, z).wall(a + door, z, a + door, y).wall(a + door, y, min(x + step, length), y)
            x += step
    w.wall(0, -h, 0, h).wall(length, -h, length, h)
    return w
mapped, tm = cached("k2_mapped", lambda: packets_of(walk(corridor(), 17.0, speed=0.6, start=(28.0, 0.0), seed=21), 1.0))
again, ta = cached("k2_again", lambda: packets_of(walk(corridor(), 17.0, speed=0.6, start=(48.6, 0.1), seed=22), 2.0))
print("trusted scans:", sum(p.trusted for p in mapped), "/", len(mapped), ";", sum(p.trusted for p in again), "/", len(again))
work = Path(HERE) / "k2"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
cfg = g1.core_config()
m = feed(MapServer(cfg), mapped); m.save(work / "map")
print("stored map: keyframes", len(m.backend.keyframes), "from x =", [round(float(tm[round(p.t, 3)][0, 3]), 1) for p in (mapped[0], mapped[-1])])
W1 = tm[round(mapped[-1].t, 3)] @ inv(mapped[-1].T_odom_imu) @ inv(m.backend.T_map_odom)
for cut in (len(mapped), 90, 60):
    m = feed(MapServer(cfg), mapped[:cut]); shutil.rmtree(work / "map"); m.save(work / "map")
    s, last = MapServer.load(cfg, work / "map"), None
    for p in again:
        s.on_packet(p); o = s.stored[0]
        s.background(1000.0 + p.t)
        if s.joined: break
        last = (o.searches, o.refused, len(o.evidence), round(o.share, 3), [round(e[1].common, 1) for e in o.evidence])
    if s.joined:
        T = W1 @ s.backend.T_map_odom @ p.T_odom_imu; real = ta[round(p.t, 3)]
        print(f"map of {len(m.backend.keyframes)} keyframes: JOINED after {p.t - again[0].t:.1f} s, {np.linalg.norm(p.T_odom_imu[:2, 3] - again[0].T_odom_imu[:2, 3]):.2f} m from the start, {len(o.evidence)} place(s), common {[round(e[1].common, 1) for e in o.evidence]} m, share {o.share:.3f}; the robot believes to be at x = {T[0, 3]:.1f} m, it is at x = {real[0, 3]:.1f} m")
    else:
        print(f"map of {len(m.backend.keyframes)} keyframes: not joined, last state {last}")
