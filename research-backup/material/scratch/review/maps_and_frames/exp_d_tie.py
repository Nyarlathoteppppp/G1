"""D: a second stored map is joined: does the pose graph stay in one piece? And what does a loop closure do then?"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from realtime.mapping.backend import MapBackend
pts = np.random.default_rng(0).uniform(-3, 3, (300, 3)).astype(np.float32)
def path(xs, y):
    b = MapBackend()
    for t, x in enumerate(xs): b.add_scan(float(t), make(None, [x, y, 0]), pts)
    b.close_keyframe(99.0) if b._part_poses else None
    return b
def parts(b):
    n = len(b.keyframes); comp = list(range(n))
    def find(i):
        while comp[i] != i: i = comp[i]
        return i
    for e in b.edges: comp[find(e[0])] = find(e[1])
    return len({find(i) for i in range(n)})
A, B = path(np.arange(0, 6, 0.6), 0.3), path(np.arange(0, 6, 0.6), -0.6)
run = path(np.arange(0, 6, 0.6), 0.0)
nA = run.join(A); print("after joining A: pieces", parts(run), "keyframes", len(run.keyframes))
nB = run.join(B); print("after joining B: pieces", parts(run), "keyframes", len(run.keyframes), "fixed", run._fixed, "= first of B", nB)
print("sigma from the robot to B's keyframes:", run.relative_sigma()[nB:nB + 3], " to A's:", np.round(run.relative_sigma()[nA:nA + 3], 3))
# the robot walks on and closes a loop with A
run.keyframes[0].T_map_imu.copy()
before = [k.T_map_imu.copy() for k in run.keyframes]
i, j = nA, len(run.keyframes[:nA]) - 1
seen = inv(before[i]) @ before[j]
run.edges.append((i, j, make(rot("z", 0.02), [0.3, 0.1, 0.0]) @ seen, 0.002, 0.02, True))
c = run.optimize()
print("correction of the robot's place", None if c is None else np.round(c[-1][:3, 3], 3), " finite:", None if c is None else all(np.isfinite(x).all() for x in c))
if c is not None:
    print("moved: run", np.round([np.linalg.norm(k.T_map_imu[:3, 3] - b[:3, 3]) for k, b in zip(run.keyframes[:nA], before)], 2))
    print("moved: A  ", np.round([np.linalg.norm(k.T_map_imu[:3, 3] - b[:3, 3]) for k, b in zip(run.keyframes[nA:nB], before[nA:])], 2))
    print("moved: B  ", np.round([np.linalg.norm(k.T_map_imu[:3, 3] - b[:3, 3]) for k, b in zip(run.keyframes[nB:], before[nB:])], 2))
