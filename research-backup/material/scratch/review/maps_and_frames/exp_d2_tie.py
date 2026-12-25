"""D, with a control: the same loop closure with one joined map, with two (as the program does it), and with two that are tied."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from realtime.mapping.backend import MapBackend
pts = np.random.default_rng(0).uniform(-3, 3, (300, 3)).astype(np.float32)
def path(x0, y, n):
    b = MapBackend()
    for t in range(n): b.add_scan(float(t), make(None, [x0 + 0.65 * t, y, 0]), pts)
    b.close_keyframe(99.0) if b._part_poses else None
    return b
def case(which, shift):
    A, B, run = path(0, 0.3, 12), path(0, -0.6, 12), path(0, 0.0, 12)
    nA = run.join(A); nB = None
    if which != "one map":
        nB = run.join(B)
        if which == "two, tied by hand":
            k, o = run.keyframes[run._newest], min(run.keyframes[nB:], key=lambda o: np.linalg.norm(o.T_map_imu[:3, 3] - run.keyframes[run._newest].T_map_imu[:3, 3]))
            run.edges.append((o.id, k.id, inv(o.T_map_imu) @ k.T_map_imu, 0.01, 0.05, False))
    before = [k.T_map_imu.copy() for k in run.keyframes]
    i, j = nA, 0                                   # first place of A and the first place of this run: seen again with a shift
    run.edges.append((i, j, make(None, shift) @ inv(before[i]) @ before[j], 0.002, 0.02, True))
    c = run.optimize()
    d = [np.linalg.norm(k.T_map_imu[:3, 3] - b[:3, 3]) for k, b in zip(run.keyframes, before)]
    print(f"{which:18s} loop shift {shift}: ", "no correction" if c is None else f"first keyframe of this run moved {d[0]:.3f} m, A at most {max(d[nA:nB]):.3f}, B at most {max(d[nB:]) if nB else 0:.3f}, robot {np.linalg.norm(c[-1][:3, 3]):.3f}")
for shift in ([0.1, 0.05, 0.0], [0.4, 0.2, 0.0]):
    for w in ("one map", "two, as joined", "two, tied by hand"): case(w, shift)
