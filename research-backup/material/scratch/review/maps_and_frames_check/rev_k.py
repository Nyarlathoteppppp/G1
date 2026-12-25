"""K: the stored map holds one meeting room. The robot starts in the next one, which is built alike. When does the program join?"""
import sys, os, shutil
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *

def meeting(x=0.0, tables=((1.6, 1.2), (4.2, 1.2)), cupboard=(5.6, 3.6), pillar=True):
    """8 x 6 m with a door in one corner, two tables, a cupboard, a pillar. `x`: where it lies in the building."""
    w = World(name="meeting")
    w.floor(x - 2, -4, x + 10, 8)
    w.wall(x, 0, x + 1.0, 0).wall(x + 1.9, 0, x + 8, 0).wall(x, 6, x + 8, 6).wall(x, 0, x, 6).wall(x + 8, 0, x + 8, 6)
    for a, b in tables: w.box(x + a, b, 0, x + a + 1.6, b + 0.8, 0.75)
    w.box(x + cupboard[0], cupboard[1], 0, x + cupboard[0] + 0.5, cupboard[1] + 1.2, 1.9)
    if pillar: w.cylinder(x + 3.4, 4.6, 0, 0.25, 2.5)
    return w

def track(w, start, seconds, seed, session): return lambda: packets_of(walk(w, seconds, speed=0.5, start=start, seed=seed), session)
mapped, _ = cached("k_mapped", track(meeting(0.0), (1.0, 3.0), 14.0, 11, 1.0))
cases = {
    "built alike": cached("k_same", track(meeting(100.0), (102.0, 3.2), 13.0, 12, 2.0)),
    "alike, cupboard 1 m further": cached("k_cup", track(meeting(100.0, cupboard=(5.6, 4.6)), (102.0, 3.2), 13.0, 13, 2.0)),
    "alike, no pillar, one table moved": cached("k_table", track(meeting(100.0, tables=((1.6, 1.2), (4.2, 0.6)), pillar=False), (102.0, 3.2), 13.0, 14, 2.0)),
}
work = Path(HERE) / "k"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
cfg = g1.core_config()
m = feed(MapServer(cfg), mapped); m.save(work / "room")
print("stored map: keyframes", len(m.backend.keyframes))
for name, (ps, truth) in cases.items():
    s, start, done = MapServer.load(cfg, work / "room"), None, None
    log = []
    for k, p in enumerate(ps):
        s.on_packet(p)
        start = p.T_odom_imu[:3, 3].copy() if start is None else start
        o = s.stored[0] if s.stored else None
        s.background(1000.0 + p.t)
        if o is not None:
            log.append((o.searches, len(o.evidence), round(o.share, 3), [round(e[1].common, 1) for e in o.evidence]))
        if s.joined and done is None:
            done = (round(p.t - ps[0].t, 1), round(float(np.linalg.norm(p.T_odom_imu[:3, 3] - start)), 2))
    print(f"{name}: ", f"JOINED with the map of the other room {done[0]} s after the first scan, {done[1]} m from the start; (searches, places, share, common) at that moment {log[-1]}" if done else f"not joined; last state {log[-1]}")
    if done:
        s.save(work / "room"); print("     and `save` overwrites the stored map without a complaint")
        m.save(work / "room")
