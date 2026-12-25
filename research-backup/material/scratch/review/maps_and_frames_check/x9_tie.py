"""Finding 9 with the real MapBackend.join/_tie/optimize; keyframes without content on a straight way, the loop edge is given instead of being matched."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from realtime.mapping.backend import MapBackend
def T(x, y=0.0): return make(None, [x, y, 0.0])
def walk_map(xs, y=0.0, drift=0.0):
    """Keyframes every metre; `drift`: sideways error per metre."""
    b = MapBackend(); pts = np.random.default_rng(0).normal(0, 1, (50, 3)).astype(np.float32)
    for i, x in enumerate(xs):
        b.add_scan(float(i), T(x, y + drift * (x - xs[0])), pts); b.close_keyframe(float(i))
    return b
def pieces(b):
    c = list(range(len(b.keyframes)))
    def f(i):
        while c[i] != i: i = c[i]
        return i
    for e in b.edges: c[f(e[0])] = f(e[1])
    return len({f(i) for i in range(len(c))})
def build(fixed_rule):
    O, L, R = walk_map(range(0, 31), 1.5), walk_map(range(-2, 6), 0.0), walk_map(range(6, 7), 0.0, 0.0)
    R._newest_before = None
    R.join(L)                                                 # recognised in the autosave (or resumed)
    if fixed_rule:                                            # what the finding proposes: only keyframes of the map just joined
        later = 1 + max([R.session] + [k.session for k in R.keyframes])
        n = R.join(O); R.edges.pop()
        kf = R.keyframes[R._newest]; o = min(R.keyframes[n:], key=lambda o: np.linalg.norm(o.T_map_imu[:3, 3] - kf.T_map_imu[:3, 3]))
        R.edges.append((o.id, kf.id, inv(o.T_map_imu) @ kf.T_map_imu, 0.01, 0.05, False))
    else:
        n = R.join(O)
    return R, n
for rule in (False, True):
    for drift in (0.1, 0.3):
        b, n = build(rule); pts = np.zeros((10, 3), np.float32) + 1
        e = b.edges[-1]; join = b.keyframes[b._newest]
        out = f"{'tie to the new map' if rule else 'as it is'}: tie goes to a keyframe of session {b.keyframes[e[0]].session} (office is {b.keyframes[-1].session}), pieces {pieces(b)}, sigma to the office {b.relative_sigma()[n:n + 31:10].round(3)}"
        for i, x in enumerate(range(7, 31)):                  # 24 m further, with drift
            b.add_scan(100.0 + i, T(x, drift * (x - 6) / 24), pts); b.close_keyframe(100.0 + i)
        last = b.keyframes[b._newest]; end = b.keyframes[n + 30]
        true = inv(end.T_map_imu) @ T(30.0, 0.0)              # the match with the office map shows where the robot really is
        b.edges.append((end.id, last.id, true, b.cfg.loop_sigma_rot, b.cfg.loop_sigma_pos, True))
        before = {k: b.keyframes[k].T_map_imu[:2, 3].copy() for k in (join.id, 3, 4)}
        c = b.optimize()
        print(out, f"| loop after 24 m with {drift} m drift: the place of the join moves {np.linalg.norm(b.keyframes[join.id].T_map_imu[:2, 3] - before[join.id]):.3f} m (it was right), the robot {np.linalg.norm(c[-1][:2, 3] + 0 * c[-1][:2, 3]):.3f} m")
