import numpy as np, time
from realtime import _core
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.world import SCENES
def ways(scene, points, cell=0.1):
    w = SCENES[scene]()
    lo, n = np.array([-12.0, -12.0]), (340, 240)
    clear = np.array([[w.clearance(np.array([lo[0] + (i + 0.5) * cell, lo[1] + (j + 0.5) * cell, 0.0])) for i in range(n[0])] for j in range(n[1])], np.float32)
    state = np.where(clear > 0.05, 1, 2).astype(np.uint8)
    f = _core.cost_to_go(_core.Grid(state, clear, cell, lo), np.array([w.goal[:2]], float), np.zeros(1, np.float32), _core.GridPlannerConfig())
    ij = np.floor((np.asarray(points)[:, :2] - lo) / cell).astype(int)
    return f[ij[:, 1], ij[:, 0]]
for scene in ("office", "crossing"):
    p = start_poses(scene, 40)
    d = ways(scene, p)
    print(scene, [(k, np.round(q, 2).tolist(), round(float(v), 1)) for k, (q, v) in enumerate(zip(p, d)) if 6 < v < 10][:12])
    print("   all", np.round(d, 1).tolist())
print("----")
for scene in ("office", "crossing"):
    p = start_poses(scene, 40); d = ways(scene, p); out = []
    for k, (q, v) in enumerate(zip(p, d)):
        if 6.5 < v < 16 and all(np.hypot(q[0] - o[1][0], q[1] - o[1][1]) > 2.0 for o in out):
            out.append((k, q, round(float(v), 1)))
    print(scene, out)
