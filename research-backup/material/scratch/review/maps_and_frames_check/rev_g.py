"""G: the join happens while the newest scans are not trusted (odometry in conflict / drifting): which pose does the last patch get?"""
import shutil, sys, os
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "g"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
m = feed(MapServer(cfg), packets); m.save("office")
from realtime.mapping.global_grid import OBSTACLE, FREE
def compare(s):                                  # obstacle cells of the office grid that have become something else, and the reverse
    a, b = m.grid, s.grid
    ya, xa = np.nonzero(a.state >= OBSTACLE); A = {(x + a._o[0], y + a._o[1]) for x, y in zip(xa, ya)}
    yb, xb = np.nonzero(b.state >= OBSTACLE); B = {(x + b._o[0], y + b._o[1]) for x, y in zip(xb, yb)}
    from scipy.ndimage import distance_transform_edt
    big = np.ones((a.state.shape[0] + 400, a.state.shape[1] + 400), bool); big[ya + 200, xa + 200] = False
    d = distance_transform_edt(big) * a.cell
    far = [d[y - a._o[1] + 200, x - a._o[0] + 200] for x, y in B if 0 <= y - a._o[1] + 200 < d.shape[0] and 0 <= x - a._o[0] + 200 < d.shape[1]]
    return len(A), len(B), int((np.array(far) > 0.15).sum())
for lost_from in (None, "first search"):
    s = MapServer.load(cfg, "office"); lost = None; frozen = None
    for k, p in enumerate(r2):
        q = ScanPacket.read(p.buffer())
        if lost is not None: q.trusted = False
        s.on_packet(q)
        o = s.stored[0] if s.stored else None
        s.background(1000 + p.t)
        if lost_from and lost is None and o is not None and o.T is not None and not o.confirmed and p.t > 3.2:
            lost, frozen = p.t, p.T_odom_imu.copy()
        if s.joined:
            break
    A, B, far = compare(s)
    moved = 0 if frozen is None else float(np.linalg.norm(p.T_odom_imu[:3, 3] - frozen[:3, 3]))
    last = s.grid.patches[s.backend._newest]; kf = s.backend.keyframes[s.backend._newest]
    off = kf.T_odom_imu @ last.T_kf_odom
    print(f"lost trust at {lost}: joined at {p.t:.1f} s = {s.joined}; the robot has moved {moved:.2f} m meanwhile; last patch lies {np.linalg.norm(off[:2, 3]):.2f} m beside its place; obstacle cells of the office {A}, now {B}, {far} of them more than 15 cm from any mapped obstacle")
